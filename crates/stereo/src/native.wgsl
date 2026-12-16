// Rectified native grids. Coarse anchors at even x and every fourth y.
@group(0) @binding(0) var<storage,read> images:array<f32>;
@group(0) @binding(1) var<storage,read> seeds:array<f32>;
@group(0) @binding(2) var<storage,read_write> matches:array<vec4f>;
const W=1536;
const N=1536*1264;
const S=768*316;
fn slope(x:f32,y:f32)->f32{
 return select(0.,x,abs(x)<y);
}
@compute @workgroup_size(16,8)
fn refine(@builtin(global_invocation_id) id:vec3u) { solve(id,false,false); }
@compute @workgroup_size(16,8)
fn local_refine(@builtin(global_invocation_id) id:vec3u) { solve(id,true,false); }
@compute @workgroup_size(16,8)
fn detail_refine(@builtin(global_invocation_id) id:vec3u) { solve(id,false,true); }
@compute @workgroup_size(16,8)
fn multiscale(@builtin(global_invocation_id) id:vec3u) {
 solve(id,false,false);
 let i=id.x+1536u*id.y+u32(N)*id.z;
 if(matches[i].x<=0.){
   solve(id,false,true);
   if(matches[i].x>0. && matches[i].y<0.90){matches[i]=vec4f(0.);}
 }
}
fn solve(id:vec3u,local:bool,detail:bool) {
 let x=i32(id.x);
 let y=i32(id.y);
 let side=i32(id.z);
 let idx=y*W+x+side*N;
 matches[idx]=vec4f(0.);
 if(x<10||x>=1526||y<10||y>=1254){return;}
 let u=(x+1)/2;
 let v=(y+2)/4;
 var anchor=u+768*v+side*S;
 var bestDist=200;
 var dx=0;
 var dy=0;
 for(var k=-1;k<=1;k++){
   for(var j=-1;j<=1;j++){
     let a=u+j+768*(v+k)+side*S;
     let xx=x-2*(u+j);
     let yy=y-4*(v+k);
     let dist=xx*xx+yy*yy;
     if(dist<bestDist && seeds[a]>0.){anchor=a;bestDist=dist;dx=xx;dy=yy;}
   }
 }
 // A distant seed supplies only a search center. Require a fresh
 // correlation peak in both images, never copy its depth.
 let gap=bestDist>25;
 if(detail && gap){
   bestDist=625;
   for(var r=2;r<=10;r+=2){
     for(var k=-1;k<=1;k++){
       for(var j=-1;j<=1;j++){
         let a=u+j*r;let b=v+k*(r/2);
         if(a<1||a>=767||b<1||b>=315){continue;}
         let d=u32(b*768+a+side*S);
         let xx=x-2*a;let yy=y-4*b;
         let dist=xx*xx+yy*yy;
         if(dist<bestDist && seeds[d]>0.){anchor=i32(d);bestDist=dist;}
       }
     }
   }
   if(bestDist>=625){matches[idx].y=-1.;return;}
   dx=0;dy=0;
 }else if(gap){matches[idx].y=-1.;return;}
 let d0=seeds[anchor];
 let gx=slope(seeds[anchor+1]-seeds[anchor-1],4.)*0.25;
 let gy=slope(seeds[anchor+768]-seeds[anchor-768],8.)*0.125;
 let center=i32(round(d0+gx*f32(dx)+gy*f32(dy)));
 let signD=select(-1,1,side==1);
 let xt=x+signD*center;
 if(xt<22||xt>=1514){return;}
 // Use 15x3 on strong contrast, 7x7 otherwise and wider support on dim patches.
 var contrast=0.;
 for(var j=-2;j<=2;j++){
   contrast+=abs(images[idx+W*j+2]-images[idx+W*j-2]);
 }
 let step=select(1,2,contrast<14.);
 let narrow=contrast>115.;
 // Limit cross-edge mixing at high contrast and unreliable coarse gradients.
 let jump=max(abs(seeds[anchor+1]-seeds[anchor-1]),abs(seeds[anchor+768]-seeds[anchor-768]));
 let compact=contrast>115. && jump>1.5;
 let span=select(select(15,9,compact || (local && contrast>170.)),7,detail);
 let width=select(7,5,detail && contrast>35.);
 let ns=select(width*width,3*span,narrow);
 var refpix:array<f32,49>;
 var offset:array<i32,49>;
 var sum=0.; var sq=0.;
 for(var k=0;k<ns;k++){
    let i=select((k%width-width/2)*step,k%span-span/2,narrow);
    let j=select((k/width-width/2)*step,k/span-1,narrow);
    let p=images[idx+i+j*W];
    if(p<0.){return;}
    refpix[k]=p;
    offset[k]=i+j*W+signD*i32(round(gx*f32(i)+gy*f32(j)));
    sum+=p;
    sq+=p*p;
 }
 let vl=f32(ns)*sq-sum*sum;
 if(vl<1800.){return;}
 var scores:array<f32,11>;
 var best=-1.; var bi=0;
 for(var t=0;t<11;t++){
    let b=y*W+xt+(1-side)*N+signD*(t-5);
    var sy=0.; var yy=0.; var xy=0.; var low=256.;
    for(var j=0;j<ns;j++){
       let p=images[b+offset[j]];
       low=min(low,p);
       sy+=p; yy+=p*p; xy+=p*refpix[j];
    }
    let vr=f32(ns)*yy-sy*sy;
    var score=-1.;
    if(low>=0. && vr>1800.){score=(f32(ns)*xy-sum*sy)*inverseSqrt(vl*vr);}
    scores[t]=score;
    if(score>best){best=score;bi=t;}
 }
 if(bi==0||bi==10||best<select(0.76,0.90,gap)){return;}
 var second=-1.;
 for(var k=0;k<11;k++){
    if(abs(k-bi)>2){second=max(second,scores[k]);}
 }
 let curve=2.*best-scores[bi-1]-scores[bi+1];
 if(curve<0.018||best-second<0.045){return;}
 // Blend a quadratic peak with a linear interpolation kernel on sharp texture.
 let diff=scores[bi+1]-scores[bi-1];
 let parab=diff*0.5/curve;
 let triangular=diff/max(0.001,best-min(scores[bi-1],scores[bi+1])+abs(diff));
 let initial=clamp(mix(parab,triangular,smoothstep(0.55,1.25,curve+abs(diff))),-0.5,0.5);
 // Solve ZNCC on the intensity segment between the winner and its
 // stronger neighbor. This models subpixel phase before peak fitting.
 let dir=select(-1,1,diff>=0.);
 let base=y*W+xt+(1-side)*N+signD*(bi-5);
 var sb=0.;var sg=0.;var bb=0.;var bg=0.;var gg=0.;var ab=0.;var ag=0.;
 for(var k=0;k<ns;k++){
   let j=base+offset[k];
   let b=images[j];
   let g=images[j+dir*signD]-b;
   sb+=b;sg+=g;bb+=b*b;bg+=b*g;gg+=g*g;ab+=refpix[k]*b;ag+=refpix[k]*g;
 }
 let m=f32(ns);
 let var_b=m*bb-sb*sb;let w=m*gg-sg*sg;let h=m*bg-sb*sg;
 let p=m*ab-sum*sb;let q=m*ag-sum*sg;
 let den=p*w-q*h;
 let t=clamp((q*var_b-p*h)/max(den,1.),0.,0.5);
 let fitted=(p+t*q)*inverseSqrt(max(1.,vl*(var_b+t*(2.*h+t*w))));
 let valid=den>1. && fitted>=best && abs(f32(dir)*t-initial)<0.24;
 var fraction=select(initial,mix(initial,f32(dir)*t,0.75),valid);
 let quality=select(best,min(1.,fitted),valid);
 // Fit normalized intensity residuals with the symmetric image gradient.
 // Limit the update to a fraction of a pixel and retain the broad estimate on weak data.
 if(local && valid && quality>0.86){
   let gain=sqrt(vl/var_b);
   var num=0.;var denom=0.;
   for(var k=0;k<ns;k++){
     let j=base+offset[k];
     let dl=images[idx+offset[k]+1]-images[idx+offset[k]-1];
     let dr=images[j+1]-images[j-1];
     let grad=0.25*f32(signD)*(dl+gain*dr);
     let residual=(refpix[k]-sum/m)-gain*(images[j]-sb/m);
     let error=residual-grad*fraction;
     let weight=1./(1.+error*error/100.);
     num+=weight*grad*error;
     denom+=weight*grad*grad;
   }
   if(denom>250.){fraction=clamp(fraction+0.5*clamp(num/denom,-0.12,0.12),-0.5,0.5);}
 }
 // Local curvature proxy in disparity pixels, not a calibrated standard deviation.
 let sigma=sqrt(max(0.0001,1.-quality)/(f32(ns)*curve));
 matches[idx]=vec4f(f32(center+bi-5)+fraction,min(quality,1.),sigma,clamp((best-second)*5.,0.2,1.));
}
