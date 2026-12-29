mod commands;
mod pending;
mod read;
mod reconnect;
mod staged;
mod status;

pub use pending::Commit;
pub use status::{State, Status};
use std::{
    fs::OpenOptions,
    os::unix::fs::OpenOptionsExt,
    path::PathBuf,
    sync::{Arc, Mutex},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::{watch, Mutex as AsyncMutex};

pub const CACHE_TTL: f64 = 600.0;
const MAX_BACKOFF: Duration = Duration::from_secs(1800);
pub const POLL_INTERVAL: Duration = Duration::from_secs(60);
pub const INITIAL_DELAY: Duration = Duration::from_secs(8);
pub const GIT_TIMEOUT: Duration = Duration::from_secs(8);
pub const STATUS_TIMEOUT: Duration = Duration::from_secs(15);
pub const PREBUILT_TIMEOUT: Duration = Duration::from_secs(30);

pub(crate) fn is_prebuilt_runtime_repo(directory: &std::path::Path) -> bool {
    directory.join("rust/runtime-manifest.json").is_file()
        && directory
            .join("rust/bin/openpilot-runtime-install")
            .is_file()
}

// A shortstat reads blob contents, which can silently fetch deferred model
// inputs again. Both summaries describe the files used by this runtime.
pub(crate) fn update_stat_args(
    directory: &std::path::Path,
    before: &str,
    after: &str,
) -> Vec<String> {
    let mut args = ["diff", "--shortstat", before, after]
        .map(str::to_owned)
        .to_vec();
    if is_prebuilt_runtime_repo(directory) {
        let dir = "openpilot/selfdrive/modeld/parallax/reality";
        args.extend([
            "--".into(),
            ".".into(),
            format!(":(top,exclude,literal){dir}/view.npz"),
            format!(
                ":(top,exclude,glob){dir}/programs_{}.pkl.zst",
                "[0-9a-f]".repeat(16)
            ),
        ]);
    }
    args
}

pub(crate) fn parse_prebuilt_resolution(code: i32, output: &str) -> Result<Option<String>, String> {
    if code != 0 {
        let message = output.trim();
        return Err(if message.is_empty() {
            format!("prebuilt runtime check failed (exit {code})")
        } else {
            message.to_owned()
        });
    }
    let trimmed = output.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    if trimmed.len() == 40
        && trimmed
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
    {
        Ok(Some(trimmed.to_owned()))
    } else {
        Err(format!("unexpected prebuilt resolver output: {trimmed}"))
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("Git status request cancelled")]
    Cancelled,
    #[error("Git status wall clock out of range")]
    Clock,
    #[error("Git status cache lock poisoned")]
    Cache,
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Launch(#[from] openpilot_process_supervision::Error),
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
}

pub struct Repository {
    pub directory: PathBuf,
    pub lock: PathBuf,
    pub launcher: PathBuf,
}

#[derive(Clone, Copy)]
enum Check {
    Cached,
    Refresh,
    Retry(Instant),
}

#[derive(Default)]
struct Cache {
    status: Option<(Instant, Status)>,
    failures: u32,
    retry: Option<Instant>,
}

impl Cache {
    fn remember(&mut self, mut status: Status, now: Instant) -> Status {
        if matches!(status.state, State::Onroad) {
            return status;
        }
        if matches!(status.state, State::Error | State::FetchError) {
            self.failures = (self.failures + 1).min(5);
            let delay = (POLL_INTERVAL * (1_u32 << self.failures)).min(MAX_BACKOFF);
            self.retry = Some(now + delay);
            status.retry_at = Some(
                status
                    .checked_at
                    .saturating_add(delay.as_secs().try_into().unwrap_or(i64::MAX)),
            );
        } else {
            self.failures = 0;
            self.retry = None;
        }
        self.status = Some((now, status.clone()));
        status
    }

    fn fresh(&self, wall: f64, now: Instant, check: Check) -> Option<Status> {
        let (completed, status) = self.status.as_ref()?;
        // Retry and reconnect bypass backoff but share a result produced while waiting.
        if let Check::Retry(started) = check {
            return (*completed >= started).then(|| status.clone());
        }
        if let Some(retry) = self.retry {
            return (now < retry).then(|| status.clone());
        }
        let age = wall - num_traits::ToPrimitive::to_f64(&status.checked_at)?;
        (matches!(check, Check::Cached) && (0.0..CACHE_TTL).contains(&age)).then(|| status.clone())
    }
}

pub(crate) fn offroad(params: &openpilot_params::Params) -> bool {
    road_flags(params, b'1', b'0')
}

pub(crate) fn onroad(params: &openpilot_params::Params) -> bool {
    road_flags(params, b'0', b'1')
}

pub(crate) fn road_known(params: &openpilot_params::Params) -> bool {
    offroad(params) || onroad(params)
}

fn road_flags(params: &openpilot_params::Params, off: u8, on: u8) -> bool {
    // Bypass Params caching when deciding whether to start or continue a transfer.
    let flag = |name: &str, value: u8| {
        std::fs::read(params.directory().join(name)).is_ok_and(|raw| raw == [value])
    };
    flag("IsOffroad", off) && flag("IsOnroad", on)
}

pub struct Service {
    repository: Repository,
    now: Arc<dyn Fn() -> f64 + Send + Sync>,
    cache: Mutex<Cache>,
    params: Option<openpilot_params::Params>,
    refresh: Arc<AsyncMutex<()>>,
}

pub(crate) struct LockedCommands<'a>(read::Context<'a>);

impl LockedCommands<'_> {
    pub(crate) async fn stage_update(
        &self,
        target: &str,
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::stage_update(&self.0, target, timeout).await {
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                Ok((1, format!("Native package installer unavailable: {error}")))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            result => result,
        }
    }

    pub(crate) async fn resolve_prebuilt(
        &self,
        base: &str,
        target: &str,
        timeout: Duration,
    ) -> Result<Result<Option<String>, String>, Failure> {
        match commands::resolve_prebuilt(&self.0, base, target, timeout).await {
            Ok((code, output)) => Ok(parse_prebuilt_resolution(code, &output)),
            Err(Failure::Cancelled) => Err(Failure::Cancelled),
            Err(error) => Ok(Err(error.to_string())),
        }
    }

    pub(crate) async fn run(
        &self,
        args: &[&str],
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::run(&self.0, args, timeout).await {
            Ok(output) => Ok(output),
            Err(Failure::Cancelled) => Err(Failure::Cancelled),
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                let repository = &self.0.service.repository.directory;
                let path: &std::path::Path = if repository.is_dir()
                    && rustix::fs::accessat(
                        rustix::fs::CWD,
                        repository,
                        rustix::fs::Access::EXEC_OK,
                        rustix::fs::AtFlags::EACCESS,
                    )
                    .is_ok()
                {
                    std::path::Path::new("git")
                } else {
                    repository
                };
                Ok((1, crate::state::io_error(error, path).to_string()))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            Err(error) => Ok((1, error.to_string())),
        }
    }
}

struct Cancellation(watch::Sender<bool>);
impl Drop for Cancellation {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

struct Completion(watch::Sender<bool>);
impl Drop for Completion {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

impl Service {
    pub(crate) fn repository(&self) -> &Repository {
        &self.repository
    }

    pub(crate) fn locked_commands(
        &self,
        lock: Arc<std::fs::File>,
        stopped: watch::Receiver<bool>,
    ) -> LockedCommands<'_> {
        LockedCommands(read::Context {
            service: self,
            lock: Some(lock),
            stopped,
        })
    }

    pub fn original(launcher: PathBuf, params: openpilot_params::Params) -> Arc<Self> {
        Self::new(
            Repository {
                directory: "/data/openpilot".into(),
                lock: std::env::var_os("CARROT_REPO_LOCK_PATH")
                    .map(PathBuf::from)
                    .unwrap_or_else(|| "/tmp/carrot_repo_update.lock".into()),
                launcher,
            },
            Some(params),
            || {
                SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|t| t.as_secs_f64())
                    .unwrap_or_default()
            },
        )
    }

    pub fn with_clock(
        repository: Repository,
        now: impl Fn() -> f64 + Send + Sync + 'static,
    ) -> Arc<Self> {
        Self::new(repository, None, now)
    }

    fn new(
        repository: Repository,
        params: Option<openpilot_params::Params>,
        now: impl Fn() -> f64 + Send + Sync + 'static,
    ) -> Arc<Self> {
        Arc::new(Self {
            repository,
            params,
            now: Arc::new(now),
            cache: Mutex::default(),
            refresh: Arc::new(AsyncMutex::new(())),
        })
    }

    fn fresh(&self, check: Check) -> Result<Option<Status>, Failure> {
        if self
            .params
            .as_ref()
            .is_some_and(|params| !road_known(params))
        {
            let mut status = Status::error("Git checks require offroad mode", (self.now)())?;
            status.state = State::Onroad;
            return Ok(Some(status));
        }
        Ok(self.cache.lock().map_err(|_| Failure::Cache)?.fresh(
            (self.now)(),
            Instant::now(),
            check,
        ))
    }

    pub(crate) fn download_only(&self) -> bool {
        self.params.as_ref().is_some_and(onroad)
    }

    pub fn clear_cache(&self) -> Result<(), Failure> {
        *self.cache.lock().map_err(|_| Failure::Cache)? = Cache::default();
        Ok(())
    }

    pub async fn wait_idle(&self) {
        let _transaction = self.refresh.lock().await;
    }

    pub async fn get(self: &Arc<Self>, force: bool) -> Result<Status, Failure> {
        let check = if force { Check::Refresh } else { Check::Cached };
        self.get_with_completion(check, None).await
    }

    pub(crate) async fn retry(self: &Arc<Self>) -> Result<Status, Failure> {
        self.get_with_completion(Check::Retry(Instant::now()), None)
            .await
    }

    async fn get_with_completion(
        self: &Arc<Self>,
        check: Check,
        completion: Option<Completion>,
    ) -> Result<Status, Failure> {
        if let Some(status) = self.fresh(check)? {
            return Ok(status);
        }
        let transaction = self.refresh.clone().lock_owned().await;
        if let Some(status) = self.fresh(check)? {
            return Ok(status);
        }
        let file = Arc::new(
            OpenOptions::new()
                .create(true)
                .truncate(false)
                .read(true)
                .write(true)
                .mode(0o600)
                .open(&self.repository.lock)?,
        );
        if rustix::fs::flock(&*file, rustix::fs::FlockOperation::NonBlockingLockExclusive).is_err()
        {
            let mut state =
                Status::error("Build or another Git operation is running", (self.now)())?;
            state.state = State::Busy;
            return Ok(state);
        }
        let (sender, stopped) = watch::channel(false);
        let cancellation = Cancellation(sender);
        let service = Arc::clone(self);
        let task = tokio::spawn(async move {
            let _completion = completion;
            let _transaction = transaction;
            let context = read::Context {
                service: &service,
                lock: Some(file),
                stopped,
            };
            let mut status = context.read().await?;
            status.checked_at =
                num_traits::ToPrimitive::to_i64(&(service.now)()).ok_or(Failure::Clock)?;
            let status = service
                .cache
                .lock()
                .map_err(|_| Failure::Cache)?
                .remember(status, Instant::now());
            Ok::<_, Failure>(status)
        });
        let result = task.await?;
        drop(cancellation);
        result
    }

    pub async fn run_loop(
        self: &Arc<Self>,
        mut stopped: watch::Receiver<bool>,
    ) -> Result<(), Failure> {
        self.run_loop_with_timing(&mut stopped, POLL_INTERVAL, INITIAL_DELAY)
            .await
    }

    pub async fn run_loop_with_timing(
        self: &Arc<Self>,
        stopped: &mut watch::Receiver<bool>,
        interval: Duration,
        initial: Duration,
    ) -> Result<(), Failure> {
        let mut schedule =
            reconnect::Schedule::new(Instant::now(), initial, reconnect::outbound_address());
        loop {
            let now = Instant::now();
            let github_down = self
                .cache
                .lock()
                .map_err(|_| Failure::Cache)?
                .status
                .as_ref()
                .is_some_and(|(_, status)| reconnect::github_unreachable(status));
            let mut check = schedule.check(now, reconnect::outbound_address(), github_down);
            if check.is_none() && github_down && schedule.should_probe(now) {
                let reachable = tokio::select! {
                    ready = reconnect::github_reachable() => ready,
                    _ = stopped.changed() => return Ok(()),
                };
                check = schedule.probed(now, Instant::now(), reachable);
            }
            if let Some(check) = check {
                let (completion, mut completed) = watch::channel(false);
                let result = tokio::select! {
                    result = self.get_with_completion(check, Some(Completion(completion))) => result,
                    _ = stopped.changed() => {
                        completed.wait_for(|done| *done).await.map_err(std::io::Error::other)?;
                        return Ok(());
                    }
                };
                if let Err(error) = &result {
                    eprintln!("[git_status] periodic check failed: {error}");
                }
                schedule.complete(
                    Instant::now(),
                    interval,
                    result.as_ref().ok().map(|s| &s.state),
                );
            }
            tokio::select! {
                _ = tokio::time::sleep(schedule.wait(Instant::now())) => {},
                _ = stopped.changed() => return Ok(()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn failures_back_off_even_for_forced_checks_and_success_resets() {
        let mut cache = Cache::default();
        let now = Instant::now();
        for delay in [120, 240, 480, 960, 1800, 1800] {
            let status = cache.remember(Status::error("offline", 100.).unwrap(), now);
            assert_eq!(status.retry_at, Some(100 + delay));
            let retry = now + Duration::from_secs(delay.try_into().unwrap());
            for check in [Check::Refresh, Check::Cached] {
                assert!(cache
                    .fresh(30000., retry - Duration::from_secs(1), check)
                    .is_some());
                assert!(cache.fresh(0., retry, check).is_none());
            }
        }
        let mut ok = Status::error("", 100.).unwrap();
        ok.state = State::Ok;
        cache.remember(ok, now);
        assert!(cache.fresh(101., now, Check::Refresh).is_none());
        assert!(cache.fresh(101., now, Check::Cached).is_some());
        cache.remember(Status::error("offline", 100.).unwrap(), now);
        assert!(cache
            .fresh(220., now + Duration::from_secs(120), Check::Refresh)
            .is_none());
    }

    #[test]
    fn retry_reuses_only_a_check_completed_since_the_click() {
        let mut cache = Cache::default();
        let now = Instant::now();
        cache.remember(Status::error("offline", 100.).unwrap(), now);
        let click = now + Duration::from_secs(1);
        let check = Check::Retry(click);
        assert!(cache.fresh(101., click, check).is_none());
        let done = click + Duration::from_secs(1);
        cache.remember(Status::error("still offline", 102.).unwrap(), done);
        assert_eq!(
            cache.fresh(102., done, check).unwrap().error,
            "still offline"
        );
        assert_eq!(
            cache.fresh(102., done, Check::Refresh).unwrap().retry_at,
            Some(342)
        );
    }

    #[tokio::test]
    async fn unknown_or_onroad_state_skips_git_before_locking() {
        let dir = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let repo = Repository {
            directory: dir.path().into(),
            lock: dir.path().join("repo.lock"),
            launcher: "not-run".into(),
        };
        let service = Service::new(repo, Some(params.clone()), || 0.);
        assert!(matches!(
            service.get(true).await.unwrap().state,
            State::Onroad
        ));
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool("IsOnroad", true).unwrap();
        assert!(matches!(
            service.get(false).await.unwrap().state,
            State::Onroad
        ));
        assert!(matches!(
            service.retry().await.unwrap().state,
            State::Onroad
        ));
        assert!(!service.repository.lock.exists());
        assert!(!service.download_only());
        params.put_bool("IsOffroad", false).unwrap();
        assert!(service.download_only());
        assert!(!offroad(&params));
        assert!(road_known(&params));
        assert!(service.fresh(Check::Refresh).unwrap().is_none());
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool("IsOnroad", false).unwrap();
        assert!(!service.download_only());
        assert!(offroad(&params));
        assert!(road_known(&params));
    }
}
