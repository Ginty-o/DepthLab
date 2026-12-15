struct Params {
 row0:vec4f, row1:vec4f, row2:vec4f,
 shape:vec4u, origin:vec4f, config:vec4f,
}
@group(0) @binding(0) var<storage,read> field:array<vec4f>;
@group(0) @binding(1) var<storage,read_write> voxels:array<vec2f>;
@group(0) @binding(2) var<uniform> p:Params;
const N=1536*1264;
@compute @workgroup_size(8,8,4)
fn integrate(@builtin(global_invocation_id) id:vec3u){
 if(any(id>=p.shape.xyz)){return;}
 let world=vec4f(p.origin.xyz+p.origin.w*vec3f(id),1.);
 let q=vec3f(dot(p.row0,world),dot(p.row1,world),dot(p.row2,world));
 if(q.z<=1.){return;}
 let pixel=q.xy*1320./q.z+vec2f(768.,632.);
 let xy=vec2i(round(pixel));
 if(any(xy<vec2i(1))||xy.x>=1535||xy.y>=1263){return;}
 let i=xy.y*1536+xy.x;
 let a=field[i];
 if(a.x<=0.){return;}
 let xr=xy.x-i32(round(a.x));
 if(xr<0||xr>=1536){return;}
 let reverse=field[N+xy.y*1536+xr].x;
 if(abs(reverse-a.x)>1.1){return;}
 let z=p.config.x/a.x;
 let residual=(z-q.z)/p.origin.w;
 // Fine pitch must not narrow the observation band below the stereo noise floor.
 let scale=max(0.1,p.origin.w);
 if(abs(z-q.z)>3.*scale){return;}
 // Local spatial support in both dimensions prevents lone rays from adding sheets.
 let h=min(abs(field[i-1].x-a.x),abs(field[i+1].x-a.x));
 let v=min(abs(field[i-1536].x-a.x),abs(field[i+1536].x-a.x));
 if(h>1.6||v>1.6){return;}
 let index=(id.x+p.shape.x*(id.y+p.shape.y*id.z))*p.shape.w;
 let old=voxels[index];
 let noise=a.z*z/a.x;
 var weight=clamp(a.y/(1.+noise*noise/(scale*scale)),0.25,1.);
 if(p.shape.w==2u){
   // Shift and add at the projected subpixel phase. Narrow the footprint
   // where the output grid samples well below one pixel.
   let offset=pixel-vec2f(xy);
   let width=clamp(p.origin.w*1320./q.z,0.25,0.55);
   // Keep edge-of-pixel support on stationary patches without inventing phase diversity.
   let kernel=max(0.14,exp(-0.5*dot(offset,offset)/(width*width)));
   let delta=clamp(residual,-3.,3.);
   let info=voxels[index+1u];
   let mean=old.x/max(old.y,0.001);
   let variance=max(0.,info.x/max(old.y,0.001)-mean*mean);
   let robust=select(1.,1./(1.+(delta-mean)*(delta-mean)/(4.+4.*variance)),old.y>4.);
   weight*=kernel*robust;
   let bin=vec2u(clamp(floor((offset+0.5)*4.),vec2f(0.),vec2f(3.)));
   let mask=u32(info.y)|(1u<<(bin.x+bin.y*4u));
   voxels[index+1u]=vec2f(info.x+weight*delta*delta,f32(mask));
 }
 voxels[index]=old+vec2f(clamp(residual,-3.,3.)*weight,weight);
}
