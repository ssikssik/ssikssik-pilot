#pragma once

#include <stddef.h>
#include <string.h>

typedef struct {
  const char *model;
  int width, height, scale;
} DisplayProfile;

static const DisplayProfile *display_profile(const char *model, const char *version) {
  static const DisplayProfile profiles[] = {
    {"tizi", 2160, 1080, 3},
    {"mici", 536, 240, 1},
  };
  if (strcmp(version, "20.8") && strcmp(version, "20.8-carrot-bt1")) return NULL;
  if (!strncmp(model, "comma ", 6)) model += 6;
  for (size_t i = 0; i < sizeof(profiles) / sizeof(profiles[0]); ++i) {
    if (!strcmp(model, profiles[i].model)) return &profiles[i];
  }
  return NULL;
}
