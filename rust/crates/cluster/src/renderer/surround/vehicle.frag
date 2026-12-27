IN vec3 fragPos;
IN vec3 fragNormal;
IN vec4 fragColor;
uniform vec4 colDiffuse;
uniform vec3 lightDir;
uniform vec3 viewPos;
void main() {
    vec4 base = fragColor * colDiffuse;
    vec3 n = normalize(fragNormal);
    vec3 v = normalize(viewPos - fragPos);
    if (dot(n, v) < 0.0) n = -n;
    vec3 l = normalize(lightDir);
    float diff = max(dot(n, l), 0.0);
    float fill = max(dot(n, normalize(vec3(0.6, 0.2, 0.4))), 0.0);
    vec3 h = normalize(l + v);
    float spec = pow(max(dot(n, h), 0.0), 40.0);
    float fres = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    float lum = dot(base.rgb, vec3(0.299, 0.587, 0.114));
    vec3 col = base.rgb * (0.46 + 0.50 * diff + 0.12 * fill);
    col += vec3(1.0, 0.99, 0.97) * spec * (0.10 + 0.30 * lum);
    col += vec3(0.96, 0.97, 1.0) * fres * 0.10 * lum;
    OUTCOLOR = vec4(min(col, vec3(1.0)), base.a);
}
