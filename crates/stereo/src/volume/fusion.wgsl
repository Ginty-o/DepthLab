// One group owns one tile for this frame. Never reorder samples across views.
struct Frame {x:vec4f,y:vec4f,z:vec4f, mode:vec4f}
@group(0) @binding(0) var<storage,read> depths:array<f32>;
@group(0) @binding(1) var<storage,read> tiles:array<vec4u>;
@group(0) @binding(2) var<storage,read_write> votes:array<vec4f>;
@group(0) @binding(3) var<uniform> frame:Frame;
@compute @workgroup_size(64)
fn integrate(@builtin(workgroup_id) group:vec3u,@builtin(local_invocation_index) tid:u32){
    let id=group.x+group.y*32768u;
    if id>=u32(frame.mode.z){return;}
    let tile=tiles[id];
    let pitch=frame.mode.x;
    let scale=frame.mode.y;
    let n=select(8u,4u,(tile.w&0x80000000u)!=0u);
    if tid>=n*n{return;}
    let step=8u/n;
    let base=(tile.w&0x7fffffffu)+tid*n;
    let origin=bitcast<vec3f>(tile.xyz);
    let dy=frame.y.xyz*f32((tid%n)*step);
    let dz=frame.z.xyz*f32((tid/n)*step);
    var pos=origin+min((dy+dz)*pitch,vec3f(1e6));
    let dx=frame.x.xyz*(pitch*f32(step));
    for(var i=0u;i<n;i++){
        let z=pos.z;
        let uv=pos.xy*(660.*scale/z);
        let pixel=vec2i(floor(min(uv,vec2f(1e6))+vec2f(384.,316.)*scale+0.25*scale));
        pos=pos+dx;
        if z<100.||any(pixel<vec2i(0))||any(pixel>=vec2i(768,632)*i32(scale)){continue;}
        let d=depths[pixel.x+pixel.y*768*i32(scale)]-z;
        if abs(d)>pitch*2.75{continue;}
        let old=votes[base+i];
        let count=u32(old.w);
        let err=d-old.x;
        let range=280./z;
        var w=clamp(range*range,0.4,1.2);
        if (count&1023u)>=3u{
            let s=err/(pitch*1.65);
            w=w/(1.+s*s);
        }
        let a=w/(w+old.y);
        let mean=old.x+min(a*err,1e6);
        let scatter=(1.-a)*(old.z+min(a*err*err,1e6));
        votes[base+i]=vec4f(mean,old.y+w,scatter,f32(count+1u+select(0u,1024u,abs(d)<pitch*select(1.85,2.25,step==2u))));
    }
}
