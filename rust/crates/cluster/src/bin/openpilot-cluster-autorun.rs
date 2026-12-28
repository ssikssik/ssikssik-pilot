fn main() -> std::process::ExitCode {
    let mut args = std::env::args_os().skip(1);
    if args.next().as_deref() == Some(std::ffi::OsStr::new("--jetson-usb")) {
        let Some(root) = args.next().filter(|_| args.next().is_none()) else {
            eprintln!("usage: openpilot-cluster-autorun --jetson-usb <asset-root>");
            return std::process::ExitCode::FAILURE;
        };
        return match openpilot_cluster::autorun::jetson_usb(std::path::Path::new(&root)) {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("Jetson USB HUD: {error}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    match openpilot_cluster::runtime::command_line(true) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            std::process::ExitCode::FAILURE
        }
    }
}
