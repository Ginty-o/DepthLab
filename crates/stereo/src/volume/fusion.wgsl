// One group owns one tile for this frame. Never reorder samples across views.
struct Frame {x:vec4f,y:vec4f,z:vec4f, mode:vec4f}
@group(0) @binding(0) var<storage,read> depths:array<f32>;
@group(0) @binding(1) var<storage,read> tiles:array<vec4u>;
@group(0) @binding(2) var<storage,read_write> votes:array<vec4f>;
@group(0) @binding(3) var<uniform> frame:Frame;
@group(0) @binding(4) var<storage,read> evidence:array<u32>;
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
        let stride=768*i32(scale);
        let at=pixel.x+pixel.y*stride;
        var value=depths[at];
        let band=frame.mode.w;
        if value==0. {continue;}
        var reliability=1.;
        if frame.x.w>0.{
            reliability=f32((evidence[at/4]>>(8u*u32(at%4)))&255u)/255.;
            if reliability==0.{continue;}
            let p=uv+vec2f(384.25,316.25)*scale-0.5;
            let xy=vec2i(floor(p));
            if all(xy>=vec2i(0)) && all(xy+1<vec2i(768,632)*i32(scale)) {
                let k=xy.x+xy.y*stride;
                let four=vec4f(depths[k],depths[k+1],depths[k+stride],depths[k+stride+1]);
                if max(max(four.x,four.y),max(four.z,four.w))-min(min(four.x,four.y),min(four.z,four.w))<=0.6 {
                    let f=fract(p);
                    value=mix(mix(four.x,four.y,f.x),mix(four.z,four.w,f.x),f.y);
                }
            }
        }
        let d=value-z;
        if abs(d)>band*2.75{continue;}
        let old=votes[base+i];
        let count=u32(old.w);
        let err=d-old.x;
        let range=280./z;
        var w=clamp(range*range,0.4,1.2)*reliability;
        if (count&1023u)>=3u{
            let s=err/(band*1.65);
            w=w/(1.+s*s);
        }
        let a=w/(w+old.y);
        let mean=old.x+min(a*err,1e6);
        let scatter=(1.-a)*(old.z+min(a*err*err,1e6));
        votes[base+i]=vec4f(mean,old.y+w,scatter,f32(count+1u+select(0u,1024u,abs(d)<band*select(1.85,2.25,step==2u))));
    }
}
