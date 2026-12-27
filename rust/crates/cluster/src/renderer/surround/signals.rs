use super::{ClusterUiRenderer, Result};
use crate::{config::WHITE, renderer::Rect, surround::signals::SignalClock};
use num_traits::ToPrimitive;
use openpilot_startup_ui::renderer::ShaderResource;

#[derive(Default)]
pub(super) struct SignalShader {
    pub(super) clock: SignalClock,
    shader: Option<ShaderResource>,
    attempted: bool,
}

impl ClusterUiRenderer {
    pub(super) fn draw_surround_signal_shader(
        &mut self,
        dark: bool,
        age: f64,
        level: f64,
    ) -> Result<bool> {
        if level < 0.001 {
            return Ok(true);
        }
        let signals = &mut self.surround.signal_shader;
        let backend = self.gfx.backend()?;
        if !signals.attempted {
            signals.attempted = true;
            let header = if backend.desktop_gl() {
                "#version 330\nout vec4 finalColor;\n#define OUTCOLOR finalColor\n"
            } else {
                "#ifdef GL_ES\nprecision highp float;\n#endif\n#define OUTCOLOR gl_FragColor\n"
            };
            let fragment = format!("{header}{}", include_str!("signals.frag"));
            match backend.load_shader("", &fragment) {
                Ok(shader)
                    if backend.shader_has_uniform(&shader, "frame")?
                        && backend.shader_has_uniform(&shader, "mode")? =>
                {
                    signals.shader = Some(shader);
                }
                Ok(_) => eprintln!("Surround HUD signal shader unavailable"),
                Err(error) => eprintln!("Surround HUD signal shader: {error}"),
            }
        }
        let Some(shader) = &signals.shader else {
            return Ok(false);
        };
        let (left, right) = signals.clock.sides;
        let hazard = left && right;
        backend.shader_vec4(
            shader,
            "frame",
            [1920. / self.width, 480. / self.height, age, level]
                .map(|value| value.to_f32().unwrap_or(0.)),
        )?;
        backend.shader_vec2(
            shader,
            "mode",
            [f32::from(u8::from(hazard)), f32::from(u8::from(!dark))],
        )?;
        backend.begin_shader(shader)?;
        let result = (|| -> Result<()> {
            if hazard {
                self.gfx.rectangle(Rect::new(895., 0., 130., 65.), WHITE)?;
            }
            if left {
                self.gfx.rectangle(Rect::new(0., 0., 448., 480.), WHITE)?;
            }
            if right {
                self.gfx
                    .rectangle(Rect::new(1472., 0., 448., 480.), WHITE)?;
            }
            Ok(())
        })();
        self.gfx.backend()?.end_shader();
        result.map(|()| true)
    }
}
