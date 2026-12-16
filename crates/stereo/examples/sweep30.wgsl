struct Frame {
    a: vec4f, b: vec4f, c: vec4f, params: vec4f,
    pixels: array<vec2f>
}
@group(0) @binding(0) var<storage,read> frame: Frame;
@group(0) @binding(1) var<storage,read_write> low: array<vec2f>;
@group(0) @binding(2) var<storage,read_write> high: array<vec2f>;

fn read_eye(uv: vec2f, eye: u32) -> vec2f {
    // Nonzero pitch selects continuous D31 interpolation on a local XY tile.
    let q = select(round(uv*32.)/32., uv, frame.params.y > 0.);
    if any(q<vec2f(0.)) || any(q>=vec2f(1535.,1263.)) { return vec2f(0.); }
    let a = u32(q.x)+1536u*(u32(q.y)+eye*1264u);
    let f = fract(q);
    return mix(mix(frame.pixels[a],frame.pixels[a+1u],f.x),
               mix(frame.pixels[a+1536u],frame.pixels[a+1537u],f.x),f.y);
}

@compute @workgroup_size(8,8)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let xy=select(vec2f(id.xy)*.1-36.,vec2f(id.xy)*frame.params.y+frame.params.zw,frame.params.y>0.);
    let xyz=vec4f(xy,1.8-.16*f32(id.z),1.);
    let s=1320./dot(frame.c,xyz);
    let uv=vec2f(dot(frame.a,xyz),dot(frame.b,xyz))*s+vec2f(768.,632.);
    let l=read_eye(uv,0u);
    let r=read_eye(uv-vec2f(frame.params.x*s,0.),1u);
    let v=l.y*r.y*vec2f(2.*l.x*r.x,l.x*l.x+r.x*r.x+.08);
    let i=id.x+720u*(id.y+720u*(id.z%27u));
    if id.z<27u { low[i]+=v; } else { high[i]+=v; }
}
