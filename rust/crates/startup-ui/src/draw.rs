use crate::{
    geometry::{Point, Rect},
    text::{Font, Measure},
    Error,
};
pub const WHITE: u32 = u32::from_le_bytes([255, 255, 255, 255]);
pub const BLACK: u32 = u32::from_le_bytes([0, 0, 0, 255]);
pub const LIGHTGRAY: u32 = u32::from_le_bytes([200, 200, 200, 255]);
pub const DARKGRAY: u32 = u32::from_le_bytes([55, 55, 55, 255]);
pub const IP: u32 = u32::from_le_bytes([230, 230, 230, 235]);
pub const BUTTON_TEXT: u32 = u32::from_le_bytes([228, 228, 228, 255]);
pub struct TextDraw<'a> {
    pub font: Font,
    pub text: &'a str,
    pub position: Point,
    pub size: f32,
    pub spacing: f32,
    pub color: u32,
}
pub struct ImageDraw {
    pub id: u32,
    pub source: Rect,
    pub destination: Rect,
    pub origin: Point,
    pub rotation: f32,
    pub tint: u32,
}
pub trait TextureResource {
    fn id(&self) -> u32;
    fn dimensions(&self) -> (i32, i32);
}
pub struct PixelBuffer<'a> {
    pub dimensions: (i32, i32),
    pub rgba: &'a [u8],
}
pub enum PolygonPaint<'a> {
    Color(u32),
    Gradient {
        start: Point,
        end: Point,
        colors: &'a [u32],
        stops: &'a [f32],
    },
}
#[derive(Clone, Copy, Debug)]
pub struct RoundedOutline {
    pub roundness: f32,
    pub segments: i32,
    pub thickness: f32,
    pub color: u32,
}
pub struct Ring {
    pub center: Point,
    pub inner: f32,
    pub outer: f32,
    pub start: f32,
    pub end: f32,
    pub segments: i32,
    pub color: u32,
}
pub trait Draw: Measure {
    /// Concrete canvases expose the same renderer for brief framebuffer changes;
    /// the painter still receives this Draw, retaining its fonts/assets/input.
    #[cfg(feature = "native")]
    fn native_renderer(&mut self) -> Option<&mut crate::renderer::Renderer> {
        None
    }
    fn rectangle_lines_ex(
        &mut self,
        _rect: Rect,
        _thickness: f32,
        _color: u32,
    ) -> Result<(), Error> {
        Err(Error::Contract("rectangle outline drawing unavailable"))
    }
    fn circle_lines(
        &mut self,
        _center: (i32, i32),
        _radius: f32,
        _color: u32,
    ) -> Result<(), Error> {
        Err(Error::Contract("circle outline drawing unavailable"))
    }
    fn integer_line(
        &mut self,
        _start: (i32, i32),
        _end: (i32, i32),
        _color: u32,
    ) -> Result<(), Error> {
        Err(Error::Contract("integer line drawing unavailable"))
    }
    fn default_text(
        &mut self,
        _text: &str,
        _position: (i32, i32),
        _size: i32,
        _color: u32,
    ) -> Result<(), Error> {
        Err(Error::Contract("default-font drawing unavailable"))
    }
    fn spline(&mut self, _points: &[Point], _thick: f32, _color: u32) -> Result<(), Error> {
        Err(Error::Contract("spline drawing unavailable"))
    }
    fn camera_plane(
        &mut self,
        _dimensions: (i32, i32),
        _format: crate::camera::PlaneFormat,
    ) -> Result<Box<dyn TextureResource>, Error> {
        Err(Error::Contract("camera plane allocation unavailable"))
    }
    fn update_camera_plane(&mut self, _texture: u32, _bytes: &[u8]) -> Result<(), Error> {
        Err(Error::Contract("camera plane upload unavailable"))
    }
    fn native_texture(&self, _texture: u32) -> Result<u32, Error> {
        Err(Error::Contract("native texture unavailable"))
    }
    fn camera(&mut self, _camera: crate::camera::CameraDraw) -> Result<(), Error> {
        Err(Error::Contract("camera drawing unavailable"))
    }
    fn ring(&mut self, _ring: Ring) -> Result<(), Error> {
        Err(Error::Contract("ring drawing unavailable"))
    }
    fn upload_image(
        &mut self,
        _pixels: PixelBuffer<'_>,
    ) -> Result<Box<dyn TextureResource>, Error> {
        Err(Error::Contract("filtered image upload unavailable"))
    }
    fn update_image(&mut self, _texture: u32, _pixels: PixelBuffer<'_>) -> Result<(), Error> {
        Err(Error::Contract("dynamic image update unavailable"))
    }

    fn rounded_outline(&mut self, _rect: Rect, _style: RoundedOutline) -> Result<(), Error> {
        Err(Error::Contract("rounded outline drawing unavailable"))
    }

    fn clear(&mut self, _color: u32) -> Result<(), Error> {
        Err(Error::Contract("background clear unavailable"))
    }
    fn upload_pixels(
        &mut self,
        _pixels: PixelBuffer<'_>,
    ) -> Result<Box<dyn TextureResource>, Error> {
        Err(Error::Contract("dynamic texture upload unavailable"))
    }

    fn rectangle_lines(&mut self, rect: Rect, color: u32) -> Result<(), Error> {
        self.border(rect, 0.0, color)
    }

    fn triangle_strip(&mut self, _points: &[Point], _color: u32) -> Result<(), Error> {
        Err(Error::Contract("triangle drawing unavailable"))
    }
    fn shaded_strip(&mut self, _points: &[Point], _paint: PolygonPaint<'_>) -> Result<(), Error> {
        Err(Error::Contract("polygon shader unavailable"))
    }
    fn colored_strip(&mut self, _points: &[Point], _colors: &[u32]) -> Result<(), Error> {
        Err(Error::Contract("colored strip drawing unavailable"))
    }

    fn rounded_segments(
        &mut self,
        rect: Rect,
        roundness: f32,
        _segments: i32,
        color: u32,
        border: bool,
    ) -> Result<(), Error> {
        if border {
            self.border(rect, roundness, color)
        } else {
            self.rounded(rect, roundness, color)
        }
    }

    fn font_scale(&self) -> f64 {
        1.0
    }
    fn circle(&mut self, _center: Point, _radius: f32, _color: u32) -> Result<(), Error> {
        Err(Error::Contract("circle drawing unavailable"))
    }
    fn circle_gradient(
        &mut self,
        _center: Point,
        _radius: f32,
        _colors: [u32; 2],
    ) -> Result<(), Error> {
        Err(Error::Contract("circle gradient drawing unavailable"))
    }
    fn gradient(&mut self, _rect: Rect, _colors: [u32; 4]) -> Result<(), Error> {
        Err(Error::Contract("gradient drawing unavailable"))
    }
    fn line(&mut self, _start: Point, _end: Point, _thick: f32, _color: u32) -> Result<(), Error> {
        Err(Error::Contract("line drawing unavailable"))
    }
    fn image(&mut self, _image: ImageDraw) -> Result<(), Error> {
        Err(Error::Contract("image drawing unavailable"))
    }
    fn emoji(
        &mut self,
        _text: &str,
        _position: Point,
        _size: f32,
        _tint: u32,
    ) -> Result<(), Error> {
        Err(Error::Contract("emoji drawing unavailable"))
    }

    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error>;
    fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error>;
    fn border(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error>;
    fn texture(
        &mut self,
        track: bool,
        rect: Rect,
        origin: Point,
        rotation: f32,
    ) -> Result<(), Error>;
    fn scissor(&mut self, rect: Option<Rect>) -> Result<(), Error>;
}
