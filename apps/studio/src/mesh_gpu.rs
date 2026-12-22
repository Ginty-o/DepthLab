//! One indexed OpenGL surface per Studio context. CPU geometry remains immutable.
use super::workbench::Geometry;
use eframe::{
    egui::*,
    egui_glow,
    glow::{self, HasContext},
};
use nalgebra::{Matrix3, Matrix4};
use std::sync::{Arc, Mutex, Weak};

#[derive(Default)]
pub struct Buffers {
    pub ordinary: Vec<[u32; 3]>,
    pub selected: Vec<[u32; 3]>,
}
pub struct Draw {
    pub colors: Option<crate::tint::Colors>,
    pub model: Arc<Geometry>,
    pub faces: Arc<Buffers>,
    pub matrix: Matrix4<f32>,
    pub rotation: Matrix3<f32>,
    pub material: i32,
    pub wire: bool,
    pub light: f32,
    pub cut: [f32; 4],
}
const VS: &str = r#"#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in float strength;
layout(location=3) in vec4 cameraRGB;
out vec3 vertexRGB;
out float confidence;
uniform mat4 mvp;
uniform int mode;
uniform mat3 rotation;
out vec3 N;
out vec3 P;
out float Z;
void main(){
  gl_Position=mvp*vec4(position,1.0);
  // Coarse live context may be slightly in front of the finer estimate.
  // Bias depth testing by one mm only when composing the two preview layers.
  // The projection and all measured positions stay unchanged.
  if(mode==8)gl_Position.z+=160.0/max(gl_Position.w+1.0,1.0);
  if(mode==9)gl_Position.z+=1.0/8192.0;
  // Camera space has +X left, +Y up and +Z away. Light in eye space.
  N=(rotation*normal)*vec3(-1.,1.,-1.);
  P=position;
  confidence=strength;
  vertexRGB=cameraRGB.rgb;
  Z=gl_Position.z;
}"#;
const FS: &str = r#"#version 330 core
in vec3 N;
in vec3 P;
in float Z;
in float confidence;
in vec3 vertexRGB;
uniform int mode;
uniform float angle;
uniform vec4 plane;
out vec4 outColor;
void main(){
  if(dot(plane.xyz,P)>plane.w)discard;
  vec3 n=N/max(length(N),0.0001);
  if(mode==11){outColor=vec4(vertexRGB,1.);return;}
  if(mode==4){outColor=vec4(n*.5+.5,1);return;}
  if(mode==6){outColor=vec4(0.07,0.12,0.16,1);return;}
  if(n.z<0.)n=-n;
  vec3 l=normalize(vec3(cos(angle),sin(angle),.85));
  vec3 v=vec3(0,0,1);
  float diff=max(dot(n,l),0.);
  float fill=max(dot(n,vec3(-.65,-.4,.5)),0.);
  float spec=pow(max(dot(n,normalize(l+v)),0.),mode==2?42.:20.);
  float rim=pow(1.-abs(n.z),3.);
  vec3 color=vec3(.49,.76,.89);
  if(mode==8 || mode==9)color=vec3(.49,.58,.66);
  if(mode==10)color=vec3(.42,.81,.88);
  if(mode==1)color=vec3(.92,.83,.69);
  if(mode==2)color=vec3(.64,.69,.75);
  if(mode==3)color=.54+.43*cos(vec3(0.,2.,4.)+Z*16.);
  if(mode==7)color=mix(vec3(.98,.49,.16),vec3(.16,.86,.77),smoothstep(.2,.75,confidence));
  if(mode==5)color=vec3(1.,.58,.12);
  color=color*(.24+.73*diff+.20*fill)+vec3(.14*rim+spec*(mode==2?.38:.11));
  outColor=vec4(color,1.);
}"#;
type Gl = glow::Context;
struct Surface {
    program: glow::Program,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    color_buffer: glow::Buffer,
    colors: Weak<Vec<[u8; 4]>>,
    ibo: glow::Buffer,
    geom: Weak<Geometry>,
    indices: Weak<Buffers>,
}
impl Surface {
    fn new(gl: &Gl) -> Result<Self, String> {
        // SAFETY: initialized and drawn only inside egui's current GL context.
        unsafe {
            let program = gl.create_program()?;
            for (kind, text) in [(glow::VERTEX_SHADER, VS), (glow::FRAGMENT_SHADER, FS)] {
                let shader = gl.create_shader(kind)?;
                gl.shader_source(shader, text);
                gl.compile_shader(shader);
                if !gl.get_shader_compile_status(shader) {
                    let e = gl.get_shader_info_log(shader);
                    gl.delete_shader(shader);
                    gl.delete_program(program);
                    return Err(e);
                }
                gl.attach_shader(program, shader);
                gl.delete_shader(shader);
            }
            gl.link_program(program);
            if !gl.get_program_link_status(program) {
                let e = gl.get_program_info_log(program);
                gl.delete_program(program);
                return Err(e);
            }
            let vao = gl.create_vertex_array()?;
            let vbo = gl.create_buffer()?;
            let color_buffer = gl.create_buffer()?;
            let ibo = gl.create_buffer()?;
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            for i in 0..2 {
                gl.enable_vertex_attrib_array(i);
                gl.vertex_attrib_pointer_f32(i, 3, glow::FLOAT, false, 28, i as i32 * 12);
            }
            gl.enable_vertex_attrib_array(2);
            gl.vertex_attrib_pointer_f32(2, 1, glow::FLOAT, false, 28, 24);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ibo));
            gl.bind_vertex_array(None);
            eprintln!("Mesh viewport: {}", gl.get_parameter_string(glow::RENDERER));
            Ok(Self {
                program,
                vao,
                vbo,
                color_buffer,
                colors: Weak::new(),
                ibo,
                geom: Weak::new(),
                indices: Weak::new(),
            })
        }
    }
    // Read back the actual card once, before accepting the renderer. Occlusion
    // must follow depth in either order. A small third triangle checks orientation.
    fn check(&mut self, gl: &Gl) -> Result<(), String> {
        let mut vertices = Vec::new();
        for z in [-0.5, 0.5] {
            for [x, y] in [[-0.85, -0.85], [0.85, -0.85], [0., 0.85]] {
                vertices.push([x, y, z, 0., 0., 1., 1.]);
            }
        }
        for [x, y] in [[0.45, 0.45], [0.95, 0.45], [0.70, 0.95]] {
            vertices.push([x, y, 0., 0., 0., 1., 1.]);
        }
        let g = Arc::new(Geometry {
            vertices,
            faces: vec![[0, 1, 2], [3, 4, 5], [6, 7, 8]],
        });
        for (z, near, far) in [(1., 0, 1), (-1., 1, 0)] {
            let mut matrix = Matrix4::identity();
            matrix[(0, 0)] = -z;
            matrix[(2, 2)] = z;
            for (ordinary, selected) in [(near, far), (far, near)] {
                let ids = Arc::new(Buffers {
                    ordinary: vec![g.faces[ordinary], g.faces[2]],
                    selected: vec![g.faces[selected]],
                });
                self.draw(
                    gl,
                    &Draw {
                        model: g.clone(),
                        colors: None,
                        faces: ids,
                        matrix,
                        rotation: Matrix3::identity(),
                        material: 4,
                        wire: false,
                        cut: [0.; 4],
                        light: 0.,
                    },
                )?;
                let pixel = |x, y| {
                    let mut p = [0u8; 4];
                    // SAFETY: 1 RGBA8 pixel in the bound 32x32 test target.
                    unsafe {
                        gl.read_pixels(
                            x,
                            y,
                            1,
                            1,
                            glow::RGBA,
                            glow::UNSIGNED_BYTE,
                            glow::PixelPackData::Slice(Some(&mut p)),
                        );
                    }
                    p
                };
                let center = pixel(16, 16);
                let expected_orange = selected == near;
                let x = if z > 0. { 5 } else { 26 };
                let upper = pixel(x, 26);
                let opposite = pixel(31 - x, 26);
                if (center[0] > center[1].saturating_add(10)) != expected_orange
                    || center[1] < 25
                    || upper[1] < 100
                    || opposite[1] > 30
                {
                    return Err(format!(
                        "Occlusion / orientation check failed at z={z}, near selected={expected_orange}: {center:?}, {upper:?}, {opposite:?}"
                    ));
                }
            }
        }
        eprintln!(
            "Mesh GPU self-test: 4/4 passes, depth 32F, front/back, selected near/far, upright asymmetric landmark"
        );
        Ok(())
    }
    fn draw(&mut self, gl: &Gl, d: &Draw) -> Result<(), String> {
        self.layer(gl, d, true)
    }
    fn layer(&mut self, gl: &Gl, d: &Draw, clear: bool) -> Result<(), String> {
        // SAFETY: indices originate in a checked Mesh, all byte ranges match the
        // six-float interleaved vertex format, and GL owns its buffer copies.
        unsafe {
            gl.use_program(Some(self.program));
            gl.bind_vertex_array(Some(self.vao));
            if self.geom.as_ptr() != Arc::as_ptr(&d.model) {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
                gl.buffer_data_u8_slice(
                    glow::ARRAY_BUFFER,
                    bytemuck::cast_slice(&d.model.vertices),
                    glow::STATIC_DRAW,
                );
                self.geom = Arc::downgrade(&d.model);
            }
            if let Some(colors) = &d.colors {
                if colors.len() != d.model.vertices.len() {
                    return Err("RGB vertex count mismatch".into());
                }
                if self.colors.as_ptr() != Arc::as_ptr(colors) {
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.color_buffer));
                    gl.buffer_data_u8_slice(
                        glow::ARRAY_BUFFER,
                        bytemuck::cast_slice(colors.as_slice()),
                        glow::STATIC_DRAW,
                    );
                    gl.vertex_attrib_pointer_f32(3, 4, glow::UNSIGNED_BYTE, true, 4, 0);
                    self.colors = Arc::downgrade(colors);
                }
                gl.enable_vertex_attrib_array(3);
            } else {
                gl.disable_vertex_attrib_array(3);
            }
            let main = &d.faces.ordinary;
            let hi = &d.faces.selected;
            if self.indices.as_ptr() != Arc::as_ptr(&d.faces) {
                gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(self.ibo));
                gl.buffer_data_size(
                    glow::ELEMENT_ARRAY_BUFFER,
                    ((main.len() + hi.len()) * 12) as i32,
                    glow::DYNAMIC_DRAW,
                );
                for (offset, data) in [(0, main), (main.len() * 12, hi)] {
                    if !data.is_empty() {
                        gl.buffer_sub_data_u8_slice(
                            glow::ELEMENT_ARRAY_BUFFER,
                            offset as i32,
                            bytemuck::cast_slice(data),
                        );
                    }
                }
                self.indices = Arc::downgrade(&d.faces);
            }
            let uniform = |key| gl.get_uniform_location(self.program, key);
            gl.uniform_matrix_4_f32_slice(uniform("mvp").as_ref(), false, d.matrix.as_slice());
            gl.uniform_matrix_3_f32_slice(
                uniform("rotation").as_ref(),
                false,
                d.rotation.as_slice(),
            );
            gl.uniform_1_f32(uniform("angle").as_ref(), d.light);
            gl.uniform_4_f32_slice(uniform("plane").as_ref(), &d.cut);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_mask(true);
            gl.depth_func(glow::LEQUAL);
            if clear {
                gl.clear_depth_f32(1.);
                gl.clear_buffer_f32_slice(glow::COLOR, 0, &[0.043, 0.071, 0.098, 1.]);
                gl.clear(glow::DEPTH_BUFFER_BIT);
            }
            gl.disable(glow::CULL_FACE);
            let pass = |mode, n: usize, offset: usize| {
                if n == 0 {
                    return;
                }
                gl.uniform_1_i32(uniform("mode").as_ref(), mode);
                gl.draw_elements(
                    glow::TRIANGLES,
                    (n * 3) as i32,
                    glow::UNSIGNED_INT,
                    (offset * 12) as i32,
                );
            };
            pass(
                if d.colors.is_some() { 11 } else { d.material },
                main.len(),
                0,
            );
            pass(5, hi.len(), main.len());
            if d.wire {
                gl.enable(glow::POLYGON_OFFSET_LINE);
                gl.polygon_offset(-1., -1.);
                gl.polygon_mode(glow::FRONT_AND_BACK, glow::LINE);
                pass(6, main.len() + hi.len(), 0);
                gl.polygon_mode(glow::FRONT_AND_BACK, glow::FILL);
                gl.disable(glow::POLYGON_OFFSET_LINE);
            }
            gl.disable(glow::DEPTH_TEST);
            gl.depth_mask(false);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.use_program(None);
            let err = gl.get_error();
            if err != glow::NO_ERROR {
                return Err(format!("OpenGL error {err:#x}"));
            }
        }
        Ok(())
    }
    fn release(&self, gl: &Gl) {
        // SAFETY: called by eframe before the context is destroyed.
        unsafe {
            gl.delete_vertex_array(self.vao);
            gl.delete_buffer(self.vbo);
            gl.delete_buffer(self.color_buffer);
            gl.delete_buffer(self.ibo);
            gl.delete_program(self.program);
        }
    }
}
struct Renderer {
    target: super::mesh_target::Target,
    surface: Surface,
    fine: Option<Surface>,
}
impl Renderer {
    fn new(gl: &Gl) -> Result<Self, String> {
        let mut target = super::mesh_target::Target::new(gl)?;
        let mut surface = Surface::new(gl).inspect_err(|_| target.release(gl))?;
        if let Err(e) = target.render(gl, true, || surface.check(gl)) {
            surface.release(gl);
            target.release(gl);
            return Err(e);
        }
        Ok(Self {
            target,
            surface,
            fine: None,
        })
    }
    fn draw(&mut self, gl: &Gl, draw: &Draw, overlay: Option<&Draw>) -> Result<(), String> {
        if overlay.is_some() && self.fine.is_none() {
            self.fine = Some(Surface::new(gl)?);
        } else if overlay.is_none()
            && let Some(layer) = self.fine.take()
        {
            layer.release(gl);
        }
        self.target.render(gl, false, || {
            self.surface.draw(gl, draw)?;
            if let (Some(layer), Some(second)) = (&mut self.fine, overlay) {
                layer.layer(gl, second, false)?;
            }
            Ok(())
        })
    }
    fn release(&self, gl: &Gl) {
        if let Some(layer) = &self.fine {
            layer.release(gl);
        }
        self.surface.release(gl);
        self.target.release(gl);
    }
}
#[derive(Clone, Default)]
pub struct Device(Arc<Mutex<Option<Result<Renderer, String>>>>);
impl Device {
    pub fn install(&self, ctx: &Context) {
        ctx.data_mut(|data| data.insert_temp(Id::unique("surface device"), self.clone()));
    }
    pub fn release(&self, gl: &Gl) {
        if let Some(Ok(surface)) = self.0.lock().unwrap().take() {
            surface.release(gl);
        }
    }
    pub fn get(ctx: &Context) -> Result<Self, String> {
        let gpu = ctx
            .data(|d| d.get_temp::<Self>(Id::unique("surface device")))
            .ok_or("OpenGL unavailable")?;
        if let Some(Err(e)) = gpu.0.lock().unwrap().as_ref() {
            return Err(e.clone());
        }
        Ok(gpu)
    }
    pub fn paint(&self, ui: &Ui, rect: Rect, draw: Draw) {
        self.paint_layers(ui, rect, draw, None)
    }
    pub fn paint_layers(&self, ui: &Ui, rect: Rect, draw: Draw, overlay: Option<Draw>) {
        let cache = self.0.clone();
        let ctx = ui.ctx().clone();
        let cb = egui_glow::CallbackFn::new(move |_, painter| {
            let gl = painter.gl();
            let mut lock = cache.lock().unwrap();
            let slot = lock.get_or_insert_with(|| Renderer::new(gl));
            if let Ok(surface) = slot
                && let Err(err) = surface.draw(gl, &draw, overlay.as_ref())
            {
                surface.release(gl);
                *slot = Err(err);
            }
            if let Err(err) = slot {
                eprintln!("Mesh GPU fallback: {err}");
                ctx.request_repaint();
            }
        });
        ui.painter().add(PaintCallback {
            rect,
            callback: Arc::new(cb),
        });
    }
}
