//! A private depth attachment so egui/default window depth availability cannot
//! affect occlusion. All names belong to the same current GL context.
use eframe::glow::{self, Context as Gl, HasContext};

pub(super) struct Target {
    fbo: glow::Framebuffer,
    color: glow::Renderbuffer,
    depth: glow::Renderbuffer,
    size: [i32; 2],
}
impl Target {
    pub fn new(gl: &Gl) -> Result<Self, String> {
        // SAFETY: only called inside a current GL callback.
        unsafe {
            let fbo = gl.create_framebuffer()?;
            let color = gl
                .create_renderbuffer()
                .inspect_err(|_| gl.delete_framebuffer(fbo))?;
            let depth = gl.create_renderbuffer().inspect_err(|_| {
                gl.delete_renderbuffer(color);
                gl.delete_framebuffer(fbo);
            })?;
            Ok(Self {
                fbo,
                color,
                depth,
                size: [0, 0],
            })
        }
    }
    pub fn release(&self, gl: &Gl) {
        // SAFETY: same context, once on shutdown or draw failure.
        unsafe {
            gl.delete_framebuffer(self.fbo);
            gl.delete_renderbuffer(self.color);
            gl.delete_renderbuffer(self.depth);
        }
    }
    fn resize(&mut self, gl: &Gl, w: i32, h: i32) -> Result<(), String> {
        if self.size == [w, h] {
            return Ok(());
        }
        // SAFETY: private framebuffer bound by render(), positive pixel sizes.
        unsafe {
            for (attachment, format, buffer) in [
                (glow::COLOR_ATTACHMENT0, glow::RGBA8, self.color),
                (glow::DEPTH_ATTACHMENT, glow::DEPTH_COMPONENT32F, self.depth),
            ] {
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(buffer));
                gl.renderbuffer_storage(glow::RENDERBUFFER, format, w, h);
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    attachment,
                    glow::RENDERBUFFER,
                    Some(buffer),
                );
            }
            if gl.check_framebuffer_status(glow::FRAMEBUFFER) != glow::FRAMEBUFFER_COMPLETE {
                return Err("Cannot allocate mesh color/depth buffer".into());
            }
        }
        self.size = [w, h];
        Ok(())
    }
    pub fn render(
        &mut self,
        gl: &Gl,
        test: bool,
        draw: impl FnOnce() -> Result<(), String>,
    ) -> Result<(), String> {
        // SAFETY: snapshot the UI target and restore it even on an allocation,
        // shader or self-test failure. Only copy color inside egui's clip region.
        unsafe {
            let mut viewport = [0; 4];
            gl.get_parameter_i32_slice(glow::VIEWPORT, &mut viewport);
            let [x, y, width, height] = viewport;
            if width <= 0 || height <= 0 {
                return Ok(());
            }
            let (w, h) = if test { (32, 32) } else { (width, height) };
            let window = gl.get_parameter_framebuffer(glow::DRAW_FRAMEBUFFER_BINDING);
            let read = gl.get_parameter_framebuffer(glow::READ_FRAMEBUFFER_BINDING);
            let rb = gl.get_parameter_renderbuffer(glow::RENDERBUFFER_BINDING);
            let scissor = gl.is_enabled(glow::SCISSOR_TEST);
            let blend = gl.is_enabled(glow::BLEND);
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::BLEND);
            gl.viewport(0, 0, w, h);
            let result = self.resize(gl, w, h).and_then(|()| draw());
            gl.bind_renderbuffer(glow::RENDERBUFFER, rb);
            gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, window);
            gl.viewport(x, y, width, height);
            if scissor {
                gl.enable(glow::SCISSOR_TEST);
            }
            if blend {
                gl.enable(glow::BLEND);
            }
            if result.is_ok() && !test {
                gl.blit_framebuffer(
                    0,
                    0,
                    w,
                    h,
                    x,
                    y,
                    x + w,
                    y + h,
                    glow::COLOR_BUFFER_BIT,
                    glow::NEAREST,
                );
            }
            gl.bind_framebuffer(glow::READ_FRAMEBUFFER, read);
            result?;
            let err = gl.get_error();
            if err != glow::NO_ERROR {
                return Err(format!("Viewport copy error {err:#x}"));
            }
            Ok(())
        }
    }
}
