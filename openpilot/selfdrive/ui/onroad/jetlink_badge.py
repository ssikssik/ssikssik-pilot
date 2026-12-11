import pyray as rl

JETLINK_COLORS = {
  'joining': rl.Color(255, 255, 0, 230),
  'ready': rl.Color(255, 255, 255, 210),
  'running': rl.Color(0, 255, 0, 230),
  'retrying': rl.Color(255, 165, 0, 230),
  'unavailable': rl.Color(255, 0, 0, 230),
}


def draw_jetlink_badge(wordmark: rl.Texture, color: rl.Color, right: float, bottom: float) -> rl.Rectangle:
  # The fixed "jetSON" label is set in WIP-FR's Wanted Sans SemiBold at 4x.
  wordmark_scale = 0.25
  scale = 0.85
  pad_x, pad_y = 10 * scale, 5 * scale
  width = wordmark.width * wordmark_scale + 2 * pad_x
  height = wordmark.height * wordmark_scale + 2 * pad_y
  bounds = rl.Rectangle(right - width, bottom - height, width, height)
  rl.draw_rectangle_rounded(bounds, 0.35, 8, rl.Color(0, 0, 0, 150))
  rl.draw_rectangle_rounded_lines_ex(bounds, 0.35, 8, 2 * scale, color)
  rl.draw_texture_ex(wordmark, rl.Vector2(bounds.x + pad_x, bounds.y + pad_y), 0, wordmark_scale, color)
  return bounds
