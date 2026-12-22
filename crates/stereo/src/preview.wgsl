// Half-height stereo. Both directions search all integer shifts.
override room: bool = false;
override stress: bool = false;
override extended: bool = false;
// Diagnostics can check the interleaved rows, or use both layers for
// unverified forward estimates. The normal matcher always uses both eyes.
override odd_rows: bool = false;
override all_rays: bool = false;
@group(0) @binding(0) var<storage,read> input: array<f32>;
@group(0) @binding(1) var<storage,read_write> output: array<vec2f>;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3u){
 let x=i32(id.x);
 let y=i32(id.y)*2+select(select(0,1,odd_rows),i32(id.z),all_rays);
 let rev=!all_rays && (id.z%2u)==1u;
 let layer=id.z/2u;
 let slope=layer==1u;
 // A 2:1 local compression in the other eye becomes 1:2 on reverse search.
 let dx=select(2,select(1,4,rev==(layer==2u)),layer==2u||layer==3u);
 let threshold=select(select(select(2500.,625.,layer==4u),120.,layer==5u),150.,room);
 let variance=select(threshold,0.001,all_rays);
 // dy=2 steps and disparity gradient -1.5. Reverse changes the shift sign.
 let stride=1536+select(0,select(3,-3,rev),slope);
 let i=y*768+x;
 let n=768*632;
 let dst=select(i/1536*768+x+i32(id.z)*(n/2),i,all_rays);
 output[dst]=vec2f(0.);
 let radius=select(2,5,room);
 let side=2*radius+1;
 let count=side*side;
 let first=select(select(select(65,12,room),3,stress),0,extended);
 let limit=min(select(500,180,room),select(x,767-x,rev)-select(2*radius,10,slope||dx==4));
 if(y<radius*2||y>=632-radius*2||x<radius*2||x>=768-radius*2||limit<=first+1){return;}
 let a=i+select(0,n,rev);
 let b=i+select(n,0,rev);
 var refpix:array<f32,121>;
 var sum=0.;
 var sq=0.;
 for(var k=0;k<count;k++){
  let p=input[a+(k/side-radius)*1536+(k%side-radius)*2];
  if(p<0.){return;}
  refpix[k]=p;
  sum+=p;
  sq+=p*p;
 }
 let varl=f32(count)*sq-sum*sum;
 if(varl<variance || (layer==5u && (sum>f32(count)*24. || varl>=2500.))){return;}
 var best=-1.;
 var second=-1.;
 var bd=0;
 var prev=-1.;
 var left=-1.;
 var right=-1.;
 for(var d=first;d<=limit;d++){
  let c=b+select(-d,d,rev);
  var sy=0.;
  var yy=0.;
  var xy=0.;
  var low=256.;
  for(var k=0;k<count;k++){
   let v=input[c+(k/side-radius)*stride+(k%side-radius)*dx];
   low=min(low,v);
   sy+=v;
   yy+=v*v;
   xy+=v*refpix[k];
  }
  let vary=f32(count)*yy-sy*sy;
  var score=-1.;
  if(low>=0. && vary>=variance){score=(f32(count)*xy-sum*sy)*inverseSqrt(varl*vary);}
  if(d==bd+1){right=score;}
  if(score>best){
    if(d-bd>2){second=max(second,best);}
    bd=d;best=score;left=prev;right=-1.;
  }else if(d-bd>2){second=max(second,score);}
  prev=score;
 }
 if((all_rays && bd>=first) || (bd>first && bd<limit && best>=select(0.78,0.66,room) && best-second>0.06)){
  var delta=0.;
  if(left> -1. && right> -1. && 2.*best>left+right){
    delta=clamp(0.5*(right-left)/(2.*best-left-right),-0.5,0.5);
  }
  output[dst]=vec2f(f32(bd)+delta,clamp(best,0.,1.));
 }
}
