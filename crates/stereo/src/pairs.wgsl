// Exact exhaustive RootSIFT nearest and runner-up, once per direction.
// A lane owns a source descriptor. Frame descriptors persist across pairs.
@group(0) @binding(0) var<storage,read> desc:array<vec4f>;
@group(0) @binding(1) var<storage,read> jobs:array<vec4u>;
@group(0) @binding(2) var<storage,read_write> best:array<vec2u>;
@compute @workgroup_size(64)
fn nearest(@builtin(global_invocation_id) gid:vec3u){
    let j=jobs[gid.y];
    if gid.x>=j.y{return;}
    var a:array<vec4f,32>;
    for(var k=0u;k<32u;k++){a[k]=desc[(j.x+gid.x)*32u+k];}
    var top=-1.;var runner=-1.;var id=0u;
    for(var i=0u;i<j.w;i++){
        var s=vec4f(0.);
        for(var k=0u;k<32u;k++){s+=a[k]*desc[(j.z+i)*32u+k];}
        let sim=(s.x+s.y)+(s.z+s.w);
        if sim>top{runner=top;top=sim;id=i;}else{runner=max(runner,sim);}
    }
    let cost=1.-top;
    let gap=0.72*(1.-runner)-cost;
    // Borderline decisions are sent back to the CPU for the reference dot product.
    let status=select(select(0u,1u,gap>0.&&cost<0.16),2u,abs(gap)<0.000008||abs(cost-0.16)<0.000008);
    best[gid.y*512u+gid.x]=vec2u(id,status);
}
