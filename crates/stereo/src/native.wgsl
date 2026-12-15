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
fn refine(@builtin(global_invocation_id) id:vec3u) {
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
 if(bestDist>25){return;}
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
 let ns=select(49,45,narrow);
 var refpix:array<f32,49>;
 var offset:array<i32,49>;
 var sum=0.; var sq=0.;
 for(var k=0;k<ns;k++){
    let i=select((k%7-3)*step,k%15-7,narrow);
    let j=select((k/7-3)*step,k/15-1,narrow);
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
 if(bi==0||bi==10||best<0.76){return;}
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
 let fraction=clamp(mix(parab,triangular,smoothstep(0.55,1.25,curve+abs(diff))),-0.5,0.5);
 // Local curvature proxy in disparity pixels, not a calibrated standard deviation.
 let sigma=sqrt(max(0.0001,1.-best)/(f32(ns)*curve));
 matches[idx]=vec4f(f32(center+bi-5)+fraction,min(best,1.),sigma,f32(step));
}
