"""Lamp-driven turn and hazard lighting for the surround display."""

from __future__ import annotations

import math

import pyray as rl

from cluster_config import DESIGN_HEIGHT, DESIGN_WIDTH

# Render only the two narrow side regions and the hazard badge. Work in
# design pixels even if the panel's active height is smaller than 480.
_FRAGMENT = """
uniform vec4 frame;  // scale x/y, seconds since the rising edge, intensity
uniform vec2 mode;   // hazards, daylight
float sat(float x) { return clamp(x, 0., 1.); }
float gauss(float d, float w) { float u = d/w; return exp(-u*u); }
float fall(float a, float b, float x) { return 1. - smoothstep(a,b,x); }
float distLine(vec2 p, vec2 a, vec2 b) {
    vec2 ba = b-a;
    return length(p-a-ba*sat(dot(p-a,ba)/dot(ba,ba)));
}

vec4 layer = vec4(0.);
void ink(vec3 rgb, float alpha) {
    float a = sat(alpha);
    layer = layer*(1.-a) + vec4(rgb*a,a);
}

void sequence(float x, float y, float t, float power) {
    // Two tapered rows of 28 lenses travel from the inside out.
    float speed = smoothstep(0.,.365,t);
    float f = 1.-x/443.;
    float z = x+.13*(y-14.);
    float ix = floor((z-19.)/14.);
    float k = 1.-ix/28.;
    float seg = smoothstep(k-.35,k-.015,speed*1.22);
    float shine = gauss(k-speed*1.20,.22);
    float lag = power*(.24+.76*speed);
    float arm = sat(1.14-x/430.)*smoothstep(f-.34,f+.03,speed*1.22);
    vec3 amb = vec3(1.,.59,.047);
    vec3 gold = vec3(1.,.75,.21);
    vec3 ice = vec3(1.,.942,.675);
    ink(amb,power*arm*(.28*exp(-y/55.)+.49*gauss(y-12.,23.)));
    ink(amb,lag*(.58*exp(-x/38.)+.23*gauss(x,15.))*(.57+.43*gauss(y,97.)));
    ink(gold,lag*.72*gauss(x-6.,4.5)*fall(105.,224.,y));
    if (ix>=0. && ix<=27. && y<40.) {
        float dx = abs(z-19.-14.*(ix+.5));
        float dy = abs(y-14.);
        vec2 dd = vec2(dx-(3.6+1.6*k),dy-(1.9+4.3*k))+1.5;
        float di = length(max(dd,0.))+min(max(dd.x,dd.y),0.)-1.5;
        float block = power*sat(.21+1.42*k)*seg;
        ink(amb,block*.47*gauss(max(0.,di),3.2));
        ink(mix(amb,gold,.38+.46*k),block*fall(-.9,.9,di));
        ink(ice,block*(.07+.80*shine+.23*gauss(y-10.,2.))*fall(-2.,-.1,di));
    }
}

void satin(float x, float v, float t, float a) {
    vec3 outer = vec3(.90,.12,.095);
    vec3 middle = vec3(1.,.27,.125);
    vec3 lip = vec3(1.,.64,.42);
    float f = smoothstep(0.,.46,t);
    float h = v/240.;
    float arc = 6.+(1.-h*h)*30.*(.35+.65*f);
    float e = gauss(v,173.)*fall(180.,267.,v);
    float band = arc-x;
    ink(outer,a*gauss(v,211.)*exp(-x/80.)*.51);
    ink(middle,a*e*exp(-x/38.)*.51);
    ink(outer,a*e*smoothstep(-2.2,2.2,band)*(.19+.39*sat(band/arc)));
    ink(middle,a*gauss(band,8.)*e*.50);
    ink(lip,a*gauss(band,3.2)*e*.65);
    float back = 3.+h*h*36.*(.70+.30*f);
    ink(middle,a*gauss(x-back,5.+8.*h)*(.78-.53*h)*fall(156.,249.,v));
    ink(lip,a*gauss(x-back,2.6+2.*h)*(.78-.64*h)*fall(162.,242.,v));
    ink(middle,a*gauss(x,17.)*gauss(v,189.)*.64);
    ink(lip,a*gauss(x,4.)*e*.82);
}

void badge(vec2 p, float a) {
    vec2 u = vec2(abs(p.x-960.),480.-p.y-32.);
    vec2 corner = vec2(20.1,15.8);
    float d = min(distLine(u,vec2(0.,-17.4),corner),distLine(u,vec2(0.,15.8),corner));
    ink(vec3(1.,.138,.058),a*.48*gauss(d,10.));
    ink(vec3(1.,.302,.199),a*fall(1.8,3.6,d));
    ink(vec3(1.,.55,.35),a*.8*gauss(d,1.8));
}

void main() {
    vec2 p = gl_FragCoord.xy * frame.xy;
    float x = min(p.x,1920.-p.x);
    float y = min(p.y,480.-p.y);
    if (mode.x < .5) sequence(x,y,frame.z,frame.w);
    else if (x < 490.) satin(x,240.-y,frame.z,frame.w);
    else badge(p,frame.w);
    vec3 color = layer.rgb/max(.0001,layer.a);
    if (mode.y > .5) color *= mode.x > .5 ? vec3(.87,.62,.57) : vec3(.96,.76,.49);
    OUTCOLOR = vec4(color,layer.a);
}
"""


def fragment_source(gl_version: int) -> str:
    if gl_version in (getattr(rl, "RL_OPENGL_33", 3), getattr(rl, "RL_OPENGL_43", 4)):
        return "#version 330\nout vec4 finalColor;\n#define OUTCOLOR finalColor\n" + _FRAGMENT
    return "#ifdef GL_ES\nprecision highp float;\n#endif\n#define OUTCOLOR gl_FragColor\n" + _FRAGMENT


class SurroundSignals:
    """Share one clock for both sides of a hazard flash and release on the falling edge."""

    def __init__(self) -> None:
        self._shader = None
        self._failed = False
        self.reset()

    def reset(self) -> None:
        self.sides = (False, False)
        self._start = self._end = self._last = None

    def update(self, now: float, lights: tuple[bool, bool]) -> tuple[float, float]:
        if self._last is not None and not 0 <= now - self._last <= .4:
            self.reset()
        self._last = now
        if any(lights):
            if self.sides != lights or self._end is not None:
                self.sides, self._start, self._end = lights, now, None
        elif self._start is not None and self._end is None:
            self._end = now
        if self._start is None:
            return 0., 0.
        age = now - self._start
        fade = 1. if self._end is None else max(0., 1. - (now - self._end) / .345)
        if fade == 0.:
            self.reset()
            return 0., 0.
        level = fade * fade * (3. - 2. * fade) * (1. - math.exp(-((age + .03) / .097) ** 2))
        return min(age, .46), level

    def close(self) -> None:
        if self._shader is not None:
            rl.unload_shader(self._shader)
            self._shader = None
        self._failed = False
        self.reset()

    def _load(self) -> None:
        shader = rl.load_shader_from_memory(rl.ffi.NULL, fragment_source(int(rl.rl_get_version())))
        # Raylib can return its default program when compilation fails.
        if not rl.is_shader_valid(shader) or shader.id == rl.rl_get_shader_id_default():
            raise RuntimeError("signal shader unavailable")
        self._shader = shader
        self._frame_loc = rl.get_shader_location(shader, "frame")
        self._mode_loc = rl.get_shader_location(shader, "mode")
        if min(self._frame_loc, self._mode_loc) < 0:
            raise RuntimeError("signal shader uniforms unavailable")
        self._frame = rl.ffi.new("float[4]")
        self._mode = rl.ffi.new("float[2]")

    def draw(self, width: int, height: int, dark: bool, age: float, level: float) -> bool:
        if self._failed:
            return False
        if level < .001:
            return True
        try:
            if self._shader is None:
                self._load()
            hazard = all(self.sides)
            self._frame[0], self._frame[1] = DESIGN_WIDTH / width, DESIGN_HEIGHT / height
            self._frame[2], self._frame[3] = age, level
            self._mode[0], self._mode[1] = float(hazard), float(not dark)
            rl.begin_shader_mode(self._shader)
            try:
                rl.set_shader_value(self._shader, self._frame_loc, self._frame, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC4)
                rl.set_shader_value(self._shader, self._mode_loc, self._mode, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC2)
                if hazard:
                    rl.draw_rectangle(DESIGN_WIDTH // 2 - 65, 0, 130, 65, rl.WHITE)
                for right, active in enumerate(self.sides):
                    if active:
                        rl.draw_rectangle(DESIGN_WIDTH - 448 if right else 0, 0, 448, DESIGN_HEIGHT, rl.WHITE)
            finally:
                rl.end_shader_mode()
            return True
        except Exception as exc:
            self._failed = True
            print(f"Surround signal lighting unavailable, using edge gradients: {exc}")
            return False
