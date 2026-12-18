// Bilinear remap at exactly the same calibrated coordinates as native::Rectifier.
// Each invocation owns one packed word and there are no byte write races.
struct Sample { base:u32, a:f32, b:f32 }
@group(0) @binding(0) var<storage,read> source:array<u32>;
@group(0) @binding(1) var<storage,read> table:array<Sample>;
@group(0) @binding(2) var<storage,read_write> rectified:array<u32>;
fn pixel(i:u32)->f32 {return f32((source[i/4u]>>((i%4u)*8u))&255u);}
// Clamp both products individually to prevent fused multiply-add contraction
// from flipping the last bit at half-integer quantization boundaries.
fn mix_cpu(x:f32,y:f32,f:f32)->f32{return min(256.,x*(1.-f))+min(256.,y*f);}
fn row(i:u32, a:f32)->f32 {return mix_cpu(pixel(i),pixel(i+1u),a);}
fn sample_at(i:u32)->u32{
    let t=table[i];
    if t.base==0u{return 0u;}
    let v=mix_cpu(row(t.base,t.a),row(t.base+1536u,t.a),t.b);
    return clamp(u32(v)+u32(fract(v)>=0.5),1u,255u);
}
@compute @workgroup_size(128)
fn rectify(@builtin(global_invocation_id) id:vec3u){
    let j=id.x+id.y*384u;
    let i=4u*j;
    rectified[j]=sample_at(i)|(sample_at(i+1u)<<8u)|(sample_at(i+2u)<<16u)|(sample_at(i+3u)<<24u);
}
