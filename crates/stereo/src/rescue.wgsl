// Offline only. Reuse the native output as scratch before refinement.
// Ordinal pairs on two scales tolerate illumination changes between eyes.
@group(0) @binding(0) var<storage,read> images:array<f32>;
@group(0) @binding(1) var<storage,read_write> codes:array<vec4u>;
@group(0) @binding(2) var<storage,read_write> seeds:array<f32>;
const W=1536;
const N=1536*1264;
@compute @workgroup_size(16,8)
fn describe(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);let y=i32(id.y);
 let i=x+W*y+N*i32(id.z);
 codes[i]=vec4u(0);
 if(x<10||x>=1526||y<10||y>=1254){return;}
 var bits=vec2u(0);var energy=0.;
 for(var k=0;k<32;k++){
   let a=(k%8-4)+(k/8-2)*W;
   let b=((k*5+2)%9-4)+((k*3+1)%7-3)*W;
   let p=images[i+a];let q=images[i+b];
   let r=images[i+2*a];let s=images[i+2*b];
   if(min(min(p,q),min(r,s))<0.){return;}
   bits=(bits<<vec2u(1))|vec2u(u32(p>q),u32(r>s));
   energy+=abs(p-q)+abs(r-s);
 }
 if(energy>150.){codes[i]=vec4u(bits,1u,0u);}
}
@compute @workgroup_size(16,4)
fn rescue(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x)*2;let y=i32(id.y)*4;let eye=i32(id.z);
 let j=id.x+768u*(id.y+316u*id.z);
 if(seeds[j]>0.){return;}
 let a=codes[x+W*y+N*eye];
 if(a.z==0u || images[x+W*y+N*eye]<0.){return;}
 let signD=select(-1,1,eye==1);
 let stop=min(800,select(x-10,1525-x,eye==1));
 var best=65u;var next=65u;var win=0;
 for(var d=128;d<=stop;d+=2){
   let b=codes[x+signD*d+W*y+N*(1-eye)];
   if(b.z==0u){continue;}
   let h=countOneBits(a.xy^b.xy);
   let cost=h.x+h.y;
   if(cost<best){
     if(d-win>4){next=best;}
     best=cost;win=d;
   }else if(d-win>4){next=min(next,cost);}
 }
 if(best<=11u && next>=best+4u){seeds[j]=f32(win);}
}