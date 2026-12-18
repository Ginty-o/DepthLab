// Offline rectified stereo. Each eye makes an independent disparity decision.
// The 2x2 reduction is centered at native pixel (2x+0.5, 2y+0.5).
const W=768;
const H=632;
const N=W*H;
const M=4*N;
@group(0) @binding(0) var<storage,read> pixels:array<u32>;
@group(0) @binding(1) var<storage,read_write> image:array<f32>;
@group(0) @binding(2) var<storage,read_write> seeds:array<f32>;
@group(0) @binding(3) var<storage,read_write> fine:array<f32>;
@group(0) @binding(4) var<storage,read_write> depths:array<f32>;
@group(0) @binding(5) var<uniform> bf:f32;
@group(0) @binding(6) var<storage,read_write> proposals:array<f32>;
fn raw(i:i32)->f32{
 return f32((pixels[i/4]>>u32((i%4)*8))&255u);
}
fn gain(v:f32)->f32{return log2(1.+v)*32.;}
@compute @workgroup_size(16,8)
fn prepare(@builtin(global_invocation_id) id:vec3u) {
 let i=i32(id.x)+i32(id.y)*W+i32(id.z)*N;
 let j=i32(id.x)*2+i32(id.y)*4*W+i32(id.z)*M;
 let a=raw(j);let b=raw(j+1);let c=raw(j+2*W);let d=raw(j+2*W+1);
 image[i]=gain(floor((a+b+c+d+2.)*0.25));
 image[2*N+j]=gain(a);image[2*N+j+1]=gain(b);
 image[2*N+j+2*W]=gain(c);image[2*N+j+2*W+1]=gain(d);
}
// Coarse search on a 9x9 footprint with 81 samples. Reject ambiguous peaks.
@compute @workgroup_size(64)
fn search(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);let y=i32(id.y);let side=i32(id.z);
 let sign=1-2*side;
 let i=x+W*y+side*N;
 proposals[i]=0.;
 let limit=min(412,select(x,W-1-x,side==1)-4);
 if(y<4||y>=H-4||x<4||x>=W-4||limit<=110){return;}
 var a0:array<f32,81>;
 var sum=0.;var sq=0.;
 for(var k=0;k<81;k++){
  let v=image[i+(k%9-4)+(k/9-4)*W];
  a0[k]=v;sum+=v;sq+=v*v;
 }
 let varl=81.*sq-sum*sum;
 if(varl<5200.){return;}
 var best=-1.;var second=-1.;var peak=0;
 var prev=-1.;var lo=-1.;var hi=-1.;
 for(var d=108;d<=limit;d++){
  let j=i+sign*(N-d);
  var r=0.;var rr=0.;var lr=0.;
  for(var k=0;k<81;k++){
   let v=image[j+(k%9-4)+(k/9-4)*W];
   r+=v;rr+=v*v;lr+=a0[k]*v;
  }
  let varr=81.*rr-r*r;
  let score=select(-1.,(81.*lr-sum*r)*inverseSqrt(varl*max(1.,varr)),varr>5200.);
  if(d==peak+1){hi=score;}
  if(score>best){
    if(d-peak>2){second=max(second,best);}
    peak=d;best=score;lo=prev;hi=-1.;
  }else if(d-peak>2){second=max(second,score);}
  prev=score;
 }
 if(peak>109&&peak<limit&&best>0.47&&best-second>0.022){
  let delta=0.5*(hi-lo)/max(0.001,2.*best-lo-hi);
  proposals[i]=f32(peak)+clamp(delta,-0.5,0.5);
 }
}
// Pick the locally supported disparity mode even where a broad search
// was ambiguous. A mode only proposes a window. Remeasure both eyes.
@compute @workgroup_size(16,8)
fn consensus(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);let y=i32(id.y);let side=i32(id.z);
 let sign=1-2*side;
 let i=x+W*y+side*N;
 seeds[i]=0.;
 if(y<5||y>=H-5||x<5||x>=W-5){return;}
 var center=0.;var support=0;
 for(var m=0;m<9;m++){
   let p=proposals[i+(m%3-1)*2+(m/3-1)*2*W];
   if(p<=109.){continue;}
   var n=0;var sum=0.;
   for(var k=0;k<25;k++){
     let q=proposals[i+(k%5-2)*2+(k/5-2)*2*W];
     if(abs(q-p)<1.8){n++;sum+=q;}
   }
   if(n>support){center=sum/f32(n);support=n;}
 }
 if(support<3){return;}
 let seed=proposals[i];
 let d=i32(round(select(center,seed,abs(center-seed)<1.25)));
 let other=x-sign*d;
 if(other<8||other>=W-8){return;}
 var a:array<f32,49>;
 var sum=0.;var sq=0.;
 for(var j=0;j<49;j++){
  let v=image[i+(j%7-3)+(j/7-3)*W];
  a[j]=v;sum+=v;sq+=v*v;
 }
 let varl=49.*sq-sum*sum;
 if(varl<1900.){return;}
 var best=-1.;var peak=0;var score:array<f32,9>;
 for(var t=0;t<9;t++){
   let b=i+sign*(N-d-t+4);
   var r=0.;var rr=0.;var lr=0.;
   for(var j=0;j<49;j++){
     let v=image[b+(j%7-3)+(j/7-3)*W];
     r+=v;rr+=v*v;lr+=a[j]*v;
   }
   let varr=49.*rr-r*r;
   score[t]=select(-1.,(49.*lr-sum*r)*inverseSqrt(varl*max(1.,varr)),varr>1900.);
   if(score[t]>best){peak=t;best=score[t];}
 }
 if(peak==0||peak==8||best<0.38){return;}
 let lo=score[peak-1];let hi=score[peak+1];
 let curve=2.*best-hi-lo;
 if(curve<0.012){return;}
 let disp=f32(d+peak-4)+clamp(0.5*(hi-lo)/curve,-0.5,0.5);
 if(abs(disp-center)<1.8&&disp>109.&&disp<412.){seeds[i]=disp;}
}
// Independent local refit using a contiguous 7x7 patch of native pixels.
// Retain only well-conditioned reciprocal subpixel matches near the coarse seed.
@compute @workgroup_size(16,8)
fn refine(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);let y=i32(id.y);let side=i32(id.z);
 let sign=1-2*side;
 let i=x+2*W*y+side*M;
 fine[i]=0.;
 let k=x/2+W*(y/2)+side*N;
 let d0=seeds[k];
 if(d0<109.||x<4||x>=2*W-4||y<4||y>=2*H-4){return;}
 let d=i32(round(d0*2.));
 let other=x-sign*d;
 if(other<8||other>=2*W-8){return;}
 var a:array<f32,49>;
 var sum=0.;var sq=0.;
 for(var j=0;j<49;j++){
   let v=image[2*N+i+(j%7-3)+(j/7-3)*2*W];
   a[j]=v;sum+=v;sq+=v*v;
 }
 let varl=49.*sq-sum*sum;
 if(varl<2500.){return;}
 var best=-1.;var peak=0;var score:array<f32,9>;
 for(var t=0;t<9;t++){
  let b=2*N+i+sign*(M-d-t+4);
  var r=0.;var rr=0.;var lr=0.;
  for(var j=0;j<49;j++){
    let v=image[b+(j%7-3)+(j/7-3)*2*W];
    r+=v;rr+=v*v;lr+=a[j]*v;
  }
  let varr=49.*rr-r*r;
  score[t]=select(-1.,(49.*lr-sum*r)*inverseSqrt(varl*max(1.,varr)),varr>2500.);
  if(score[t]>best){peak=t;best=score[t];}
 }
 if(peak==0||peak==8||best<0.42){return;}
 let lo=score[peak-1];let hi=score[peak+1];
 let curve=2.*best-hi-lo;
 if(curve<0.012){return;}
 for(var t=0;t<9;t++){if(abs(t-peak)>2&&best-score[t]<0.015){return;}}
 let sub=clamp(0.5*(hi-lo)/curve,-0.5,0.5);
 fine[i]=f32(d+peak-4)+sub;
}
@compute @workgroup_size(16,8)
fn check(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);let y=i32(id.y);
 let i=x+y*W;
 let d=seeds[i];
 depths[i]=0.;
 for(var k=0;k<4;k++){depths[N+2*x+4*y*W+k%2+(k/2)*2*W]=0.;}
 if(d<=109.){return;}
 let u=i-i32(round(d));
 if(abs(seeds[N+u]-d)>=1.15){return;}
 var support=0;
 for(var k=0;k<9;k++){
   if(abs(seeds[i+(k%3-1)+(k/3-1)*W]-d)<1.75){support++;}
 }
 if(support<4||image[i]<=64.||image[i]>=gain(248.)||image[N+u]<=64.||image[N+u]>=gain(248.)){return;}
 let z=bf/d;
 depths[i]=z;
 for(var k=0;k<4;k++){
   let j=2*x+4*y*W+k%2+(k/2)*2*W;
   let dd=fine[j];
   if(dd<=0.){continue;}
   let r=j+M-i32(round(dd));
   if(abs(fine[r]-dd)>1.25||raw(j)<=3.||raw(j)>=248.||raw(r)<=3.||raw(r)>=248.){continue;}
   let zz=2.*bf/dd;
   if(zz>155.&&zz<550.&&abs(zz-z)<2.5){depths[N+j]=zz;}
 }
}
