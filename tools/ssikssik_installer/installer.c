// Standalone AGNOS setup executable. No openpilot checkout is required at startup.
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include "raylib.h"
#include "payload.h"

static int matches(const char *path, const char *a, const char *b) {
  char line[128] = {0};
  FILE *f = fopen(path, "r");
  if (!f) return 0;
  int read_ok = fgets(line, sizeof(line), f) != NULL;
  fclose(f);
  line[strcspn(line, "\r\n")] = 0;
  return read_ok && (!strcmp(line, a) || !strcmp(line, b));
}

static void show(Font font, const char *message, int progress) {
  BeginDrawing();
  ClearBackground((Color){13, 20, 30, 255});
  DrawTextEx(font, "ssikssik-pilot", (Vector2){24, 20}, 46, 0, WHITE);
  DrawTextEx(font, "main", (Vector2){416, 30}, 32, 0, SKYBLUE);
  DrawTextEx(font, message, (Vector2){24, 106}, 30, 0, WHITE);
  DrawRectangle(24, 178, 488, 12, DARKGRAY);
  DrawRectangle(24, 178, 488 * progress / 100, 12, SKYBLUE);
  EndDrawing();
}

static int install(Font font) {
  int fd[2];
  if (pipe(fd)) return -1;
  FILE *stream = fdopen(fd[0], "r");
  if (!stream) {
    close(fd[0]);
    close(fd[1]);
    return -1;
  }
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    if (dup2(fd[1], STDOUT_FILENO) < 0 || dup2(fd[1], STDERR_FILENO) < 0) _exit(126);
    close(fd[1]);
    execl("/bin/bash", "bash", "-c", script, (char *)NULL);
    _exit(127);
  }
  close(fd[1]);
  if (pid < 0) {
    fclose(stream);
    return -1;
  }
  char line[512];
  int last = 0, ch;
  size_t n = 0;
  while ((ch = fgetc(stream)) != EOF) {
    if (ch != '\r' && ch != '\n') {
      if (n < sizeof(line)-1) line[n++] = (char)ch;
      continue;
    }
    line[n] = 0;
    n = 0;
    int pct, value = 0;
    if (sscanf(line, "Receiving objects: %d%%", &pct) == 1 && pct >= 0 && pct <= 100) value = pct * 85 / 100;
    if (sscanf(line, "Updating files: %d%%", &pct) == 1 && pct >= 0 && pct <= 100) value = 85 + pct * 14 / 100;
    if (value > last) {
      last = value;
      show(font, value < 85 ? "Downloading..." : "Preparing files...", value);
    }
    if (strstr(line, "fatal:") || strstr(line, "error:")) fprintf(stderr, "%s\n", line);
  }
  fclose(stream);
  int status;
  while (waitpid(pid, &status, 0) < 0) if (errno != EINTR) return -1;
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

int main(void) {
  if (access("/AGNOS", F_OK) || chdir("/data") ||
      !matches("/sys/firmware/devicetree/base/model", "comma mici", "mici") ||
      !matches("/VERSION", "20.8", "20.8-carrot-bt1")) return 1;
  int lock = open(".", O_RDONLY | O_DIRECTORY);
  if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB)) return 1;
  InitWindow(536, 240, "ssikssik-pilot");
  if (!IsWindowReady()) return 1;
  Font font = LoadFontFromMemory(".ttf", font_data, sizeof(font_data), 48, NULL, 0);
  // A freshly reset board may still be waiting for network time for TLS.
  if (time(NULL) < 1704067200) {
    show(font, "Waiting for network time...", 0);
    for (int i = 0; i < 60 && time(NULL) < 1704067200; ++i) sleep(1);
  }
  show(font, "Connecting to GitHub...", 0);
  int rc = install(font);
  show(font, rc == 0 ? "Finishing setup..." : rc == 10 ? "Existing installation protected" : "Install failed. Check Wi-Fi and disk.", rc == 0 ? 100 : 0);
  sleep(rc == 0 ? 60 : 8);
  UnloadFont(font);
  CloseWindow();
  return rc == 0 ? 0 : 1;
}
