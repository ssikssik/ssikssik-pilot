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
#include "device.h"

static int read_value(const char *path, char *line, int size) {
  FILE *f = fopen(path, "r");
  if (!f) return 0;
  int read_ok = fgets(line, size, f) != NULL;
  fclose(f);
  if (!read_ok) return 0;
  line[strcspn(line, "\r\n")] = 0;
  return 1;
}

static const DisplayProfile *display;

static void show(Font font, const char *message, int progress) {
  const int scale = display->scale;
  const int x = (display->width - 488 * scale) / 2;
  const int y = (display->height - 240 * scale) / 2;
  const int width = 488 * scale;
  int size = 30 * scale;
  while (size > 16 && MeasureTextEx(font, message, size, 0).x > width) --size;
  BeginDrawing();
  ClearBackground((Color){13, 20, 30, 255});
  DrawTextEx(font, "ssikssik-pilot", (Vector2){x, y + 20 * scale}, 46 * scale, 0, WHITE);
  DrawTextEx(font, "main", (Vector2){x + 392 * scale, y + 30 * scale}, 32 * scale, 0, SKYBLUE);
  DrawTextEx(font, message, (Vector2){x, y + 106 * scale}, size, 0, WHITE);
  DrawRectangle(x, y + 178 * scale, width, 12 * scale, DARKGRAY);
  DrawRectangle(x, y + 178 * scale, width * progress / 100, 12 * scale, SKYBLUE);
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
  char model[128], version[128];
  if (access("/AGNOS", F_OK) ||
      !read_value("/sys/firmware/devicetree/base/model", model, sizeof(model)) ||
      !read_value("/VERSION", version, sizeof(version))) return 1;
  display = display_profile(model, version);
  if (!display || chdir("/data")) return 1;
  int lock = open(".", O_RDONLY | O_DIRECTORY);
  if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB)) return 1;
  InitWindow(display->width, display->height, "ssikssik-pilot");
  if (!IsWindowReady()) return 1;
  Font font = LoadFontFromMemory(".ttf", font_data, sizeof(font_data), 48 * display->scale, NULL, 0);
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
