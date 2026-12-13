//! Native color/depth pass. Scene revisions share immutable GPU buffers across instances.
use super::*;
use dorobot_studio_core::survey::mesh::{Element, Mesh, Mode, Selection, SurfaceFinish, Tessellation};
use dorobot_studio_core::survey::scene::viewport::NEAR_W;
use std::collections::HashSet;

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    use mod.math.*
    use mod.shader.*
    use mod.draw
    use mod.geom

    mod.draw.AisleShadow = mod.std.set_type_default() do #(DrawShadow::script_shader(vm)){
        alpha_blend:false backface_culling:false
        geom:vertex_buffer(geom.PbrVertex,geom.PbrGeom)
        vertex_pos:vertex_position(vec4f) fb0:fragment_output(0,vec4f)
        world_z:varying(float) light_depth:varying(float)
        vertex:fn(){
            let p=self.geom.pos_nx.xyz*self.stretch
            let a=self.rotation
            let world=vec3(a.x*p.x-a.y*p.y,a.y*p.x+a.x*p.y,p.z)*self.pose.w+self.pose.xyz
            self.world_z=world.z
            self.vertex_pos=self.projection*vec4(world,1.0)
            self.light_depth=(self.projection*vec4(world,1.0)).z
        }
        fragment:fn(){
            if self.world_z>self.section {discard()}
            self.fb0=vec4(self.light_depth,0.0,0.0,1.0)
        }
    }
    mod.draw.AisleSurface = mod.std.set_type_default() do #(DrawSurface::script_shader(vm)){
        alpha_blend:false backface_culling:false
        vertex_pos:vertex_position(vec4f) fb0:fragment_output(0,vec4f) fb1:fragment_output(1,vec4f)
        geom:vertex_buffer(geom.PbrVertex,geom.PbrGeom)
        draw_call:uniform_buffer(draw.DrawCallUniforms)
        draw_pass:uniform_buffer(draw.DrawPassUniforms)
        draw_list:uniform_buffer(draw.DrawListUniforms)
        v_color:varying(vec4f) v_bary:varying(vec3f) v_edge:varying(vec3f)
        v_vertex:varying(vec3f) v_world:varying(vec3f) v_finish:varying(vec2f)
        vertex:fn(){
            let p=self.geom.pos_nx.xyz
            self.v_color=self.geom.color
            self.v_finish=vec2(self.geom.pos_nx.w,self.geom.tangent.w)
            self.v_bary=self.geom.ny_nz_uv.xyz
            self.v_edge=self.geom.tangent.xyz
            let bits=self.geom.ny_nz_uv.w
            self.v_vertex=vec3(mod(bits,2.0),mod(floor(bits/2.0),2.0),floor(bits/4.0))
            if self.layer>1.5{
                self.v_world=p
                self.vertex_pos=vec4(p.xy,0.00001,1.0)
            } else if self.layer>0.5{
                self.v_world=(self.projection*vec4(p.xy,0.0,1.0)).xyz
                self.vertex_pos=vec4(p.xy,0.99999,1.0)
            } else {
                let a=self.rotation.xy
                let v=p*self.stretch
                let q=vec3(a.x*v.x-a.y*v.y,a.y*v.x+a.x*v.y,v.z)*self.pose.w+self.pose.xyz
                self.v_world=q
                let clip=self.projection*vec4(q,1.0)
                self.vertex_pos=clip
            }
        }
        pixel:fn(){
            if self.layer>1.5{return vec4(self.v_color.xyz,0.76)}
            if self.layer>0.5{
                if self.v_world.z<0.00002{return vec4(0.15,0.157,0.166,1.0)}
                let grid=self.v_world.xy*(2.0/self.v_world.z)
                let fw=max(abs(dFdx(grid))+abs(dFdy(grid)),vec2(0.00001))
                let dist=abs(fract(grid+0.5)-0.5)/fw
                let fine=(1.0-smoothstep(0.0,1.0,min(dist.x,dist.y)))*(1.0-smoothstep(0.15,0.7,max(fw.x,fw.y)))
                let axis=abs(grid)/fw
                let base=mix(vec3(0.15,0.157,0.166),vec3(0.218,0.224,0.234),fine)
                let red=mix(base,self.grid_u,1.0-smoothstep(0.0,1.1,axis.y))
                return vec4(mix(red,self.grid_v,1.0-smoothstep(0.0,1.1,axis.x)),1.0)
            }
            if self.v_world.z>self.section {discard()}
            let bary=self.v_bary
            let gx=dFdx(bary) let gy=dFdy(bary)
            let inv=max(sqrt(gx*gx+gy*gy),vec3(0.000001))
            let dist=bary/inv
            // Each face draws half of a shared edge, so half a point on either side gives a crisp
            // one-point line on any display; selected edges are twice as wide.
            let half=0.5*max(self.draw_pass.dpi_factor,1.0)
            let lines=(vec3(1.0)-smoothstep(vec3(half-0.5),vec3(half+0.5),dist))*step(vec3(0.5),self.v_edge)
            let hot=(vec3(1.0)-smoothstep(vec3(2.0*half-0.5),vec3(2.0*half+0.5),dist))*step(vec3(1.5),self.v_edge)
            let gold=vec3(1.0,0.56,0.19)
            let edge=self.wire*max(lines.x,max(lines.y,lines.z))
            let active=max(hot.x,max(hot.y,hot.z))
            let tangent=cross(dFdx(self.v_world),dFdy(self.v_world))
            let facing=tangent/max(length(tangent),0.00000001)
            let n=facing*sign(dot(facing,self.viewer))
            let light=vec3(-0.36,-0.48,0.8)
            let rough=clamp(self.v_finish.x,0.045,1.0)
            let metal=clamp(self.v_finish.y,0.0,1.0)
            let diffuse=0.36+0.23*(0.5+0.5*n.z)+0.52*max(0.0,dot(n,light))
            let base=pow(max(self.v_color.xyz,vec3(0.0)),vec3(2.2))
            let ndv=clamp(dot(n,self.viewer),0.0,1.0)
            let reflectdir=2.0*ndv*n-self.viewer
            let hemi=smoothstep(-0.55,0.7,reflectdir.z)
            let studio_sky=mix(vec3(0.12,0.13,0.15),vec3(0.53,0.62,0.76),hemi)
            let lobe=mix(95.0,3.0,rough*rough)
            let key=pow(max(0.0,dot(reflectdir,light)),lobe)
            let fill=pow(max(0.0,dot(reflectdir,vec3(0.78,0.48,0.40))),lobe*0.65)
            let illumination=studio_sky+(vec3(2.6,2.5,2.3)*key+vec3(1.1,1.25,1.5)*fill)*(1.0-rough*0.58)
            let f0=mix(vec3(0.04),base,metal)
            let fresnel=f0+(max(vec3(1.0-rough),f0)-f0)*pow(1.0-ndv,5.0)
            let radiance=base*diffuse*(1.0-metal)*(vec3(1.0)-fresnel)+illumination*fresnel
            // Project the metric editing grid onto visible horizontal geometry at grade.
            let xy=self.v_world.xy*2.0
            let width=max(abs(dFdx(xy))+abs(dFdy(xy)),vec2(0.00001))
            let line=abs(fract(xy+0.5)-0.5)/width
            let grid=(1.0-smoothstep(0.0,1.0,min(line.x,line.y)))*(1.0-smoothstep(0.16,0.52,max(width.x,width.y)))
            let metres=abs(fract(0.5*xy+0.5)-0.5)/(0.5*width)
            let major=(1.0-smoothstep(0.0,1.0,min(metres.x,metres.y)))*(1.0-smoothstep(0.32,1.04,max(width.x,width.y)))
            let axes=vec2(1.0)-smoothstep(vec2(0.0),vec2(1.2),abs(xy)/width)
            let floor=self.floor_grid*step(0.97,n.z)*(1.0-smoothstep(0.002,0.02,abs(self.v_world.z)))
            let shaded=pow(max(radiance,vec3(0.0)),vec3(1.0/2.2))*(1.0-(0.07*grid+0.09*major)*floor)
            let x_axis=mix(shaded,vec3(0.63,0.26,0.26),0.55*axes.y*floor)
            let lit=mix(x_axis,vec3(0.28,0.49,0.26),0.55*axes.x*floor)
            // Keep the floor a step darker than the objects standing on it.
            let ground=step(0.97,n.z)*(1.0-smoothstep(0.002,0.02,abs(self.v_world.z)))
            let rel=self.v_world.xy-self.start_pad.xy
            let cs=cos(self.start_pad.z) let sn=sin(self.start_pad.z)
            let local=vec2(cs*rel.x+sn*rel.y,cs*rel.y-sn*rel.x)
            let px=max(abs(dFdx(local))+abs(dFdy(local)),vec2(0.00001))
            let margin=min((0.29-abs(local.x))/px.x,(0.31-abs(local.y))/px.y)
            let inside=step(0.0,margin)
            let border=inside*(1.0-smoothstep(0.6,1.8,margin))
            let arrow=step(-0.12,local.x)*step(local.x,0.2)*step(abs(local.y),0.11*(0.2-local.x)/0.32)
            let pad=ground*self.start_pad.w*clamp(0.16*inside+0.8*border+0.5*arrow,0.0,1.0)
            let toned=mix(lit*(1.0-0.28*ground),vec3(0.20,0.69,0.63),pad)
            let solid=mix(mix(self.v_color.xyz,toned,self.studio),gold,self.v_color.w*0.46)
            if self.placement>0.5 {
                let tint=mix(vec3(0.35,0.9,0.74),vec3(0.95,0.34,0.24),step(1.5,self.placement))
                return vec4(mix(solid,tint,0.25),1.0)
            }
            if self.wire<0.5 {return vec4(solid,self.mask)}
            let wire=mix(mix(solid,vec3(0.03,0.035,0.045),0.92*edge),vec3(1.0,0.74,0.32),active)
            // Screen distance to each corner: invert the barycentric gradients of the other two
            // coordinates, which locally map pixels to barycentric offsets. Round dots on any triangle.
            let d0=gx.y*gy.z-gy.y*gx.z
            let d1=gx.z*gy.x-gy.z*gx.x
            let d2=gx.x*gy.y-gy.x*gx.y
            let s0=sign(d0)*max(abs(d0),0.0000000001)
            let s1=sign(d1)*max(abs(d1),0.0000000001)
            let s2=sign(d2)*max(abs(d2),0.0000000001)
            let corner=vec3(
                length(vec2(gy.z*bary.y-gy.y*bary.z,gx.y*bary.z-gx.z*bary.y)/s0),
                length(vec2(gy.x*bary.z-gy.z*bary.x,gx.z*bary.x-gx.x*bary.z)/s1),
                length(vec2(gy.y*bary.x-gy.x*bary.y,gx.x*bary.y-gx.y*bary.x)/s2))
            // Vertex dots mark the editable topology in every mode: about 1.6 pt across when faces or
            // edges are being picked and 2.5 pt when vertices are.
            let radius=mix(3.2,5.0,self.vertex_mode)*half
            let dots=vec3(1.0)-smoothstep(vec3(radius-1.0),vec3(radius),corner)
            let selected=dots*self.v_vertex
            let points=mix(wire,vec3(0.02,0.025,0.03),mix(0.85,1.0,self.vertex_mode)*max(dots.x,max(dots.y,dots.z)))
            return vec4(mix(points,gold,self.vertex_mode*max(selected.x,max(selected.y,selected.z))),self.mask)
        }
        fragment:fn(){
            self.fb0=self.pixel()
            if self.layer<0.5 { self.fb1=vec4(self.v_world,1.0) }
            else { self.fb1=vec4(0.0) }
        }
    }
    mod.draw.AisleViewportComposite=mod.std.set_type_default() do #(DrawComposite::script_shader(vm)){
        ..mod.draw.DrawQuad
        surface:texture_2d(float) positions:texture_2d(float) shadowmap:texture_2d(float)
        blocked:fn(uv:vec2,offset:vec2,depth:float,slope:vec2)->float{
            let sample_uv=(floor(uv*1024.0)+vec2(0.5)+offset)/1024.0
            let receiver=depth+dot(sample_uv-uv,slope)
            return step(self.shadowmap.sample(sample_uv).x,receiver)
        }
        cast_shadow:fn(world:vec3,n:vec3)->float{
            let light=(self.light_projection*vec4(world,1.0)).xyz
            let uv=vec2(light.x*0.5+0.5,0.5-light.y*0.5)
            if min(min(uv.x,uv.y),min(1.0-uv.x,1.0-uv.y))<0.002 {return 0.0}
            // Compare each shadow texel against its own point on the receiver plane.
            let incidence=dot(n,vec3(-0.36,-0.48,0.8))
            let basis=vec2(dot(n,vec3(0.8,-0.6,0.0)),-dot(n,vec3(0.48,0.64,0.6)))
            let slope=basis*0.96*sign(incidence)/max(abs(incidence),0.08)
            let z=light.z-0.0011
            let dx=vec2(1.0,0.0) let dy=vec2(0.0,1.0)
            let center=self.blocked(uv,vec2(0.0),z,slope)*4.0
            let axes=self.blocked(uv,dx,z,slope)+self.blocked(uv,-dx,z,slope)+self.blocked(uv,dy,z,slope)+self.blocked(uv,-dy,z,slope)
            let corners=self.blocked(uv,dx+dy,z,slope)+self.blocked(uv,-dx+dy,z,slope)+self.blocked(uv,dx-dy,z,slope)+self.blocked(uv,-dx-dy,z,slope)
            return (center+2.0*axes+corners)/16.0
        }
        occlusion:fn(uv:vec2,p:vec3,n:vec3)->float {
            let sample=self.positions.sample(uv)
            let delta=sample.xyz-p
            let distance=length(delta)
            let horizon=clamp(dot(delta,n)/max(distance,0.0001)-0.06,0.0,1.0)
            return sample.w*horizon*(1.0-smoothstep(0.04,0.55,distance))
        }
        selection_edge:fn(uv:vec2,mask:float,receiver:vec4)->float {
            let neighbor=self.surface.sample(uv).w
            let edge=smoothstep(0.12,0.4,mask-neighbor)
            if edge<0.001 || neighbor>0.72 {return 0.0}
            if receiver.w<0.5 {return edge}
            let selected=self.positions.sample(uv)
            // A selected surface behind the receiving pixel cannot outline a foreground object.
            let depth=dot(selected.xyz-receiver.xyz,self.viewer)
            return edge*step(-0.003,depth)
        }
        pixel:fn(){
            let uv=self.pos
            let color=self.surface.sample(uv)
            if color.w>0.68 && color.w<0.84{return vec4(color.xyz,1.0)}
            let dx=vec2(1.2/max(1.0,self.rect_size.x),0.0)
            let dy=vec2(0.0,1.2/max(1.0,self.rect_size.y))
            let geometry=self.positions.sample(uv)
            let ox=dx*1.75 let oy=dy*1.75 let od=(dx+dy)*1.25 let oe=(dx-dy)*1.25
            let outline=max(max(max(self.selection_edge(uv+ox,color.w,geometry),self.selection_edge(uv-ox,color.w,geometry)),
                                max(self.selection_edge(uv+oy,color.w,geometry),self.selection_edge(uv-oy,color.w,geometry))),
                            max(max(self.selection_edge(uv+od,color.w,geometry),self.selection_edge(uv-od,color.w,geometry)),
                                max(self.selection_edge(uv+oe,color.w,geometry),self.selection_edge(uv-oe,color.w,geometry))))
            if self.studio<0.5{return vec4(mix(color.xyz,vec3(1.0,0.56,0.17),outline),1.0)}
            if geometry.w<0.5{return vec4(mix(color.xyz,vec3(1.0,0.56,0.17),outline),1.0)}
            let tangent=cross(dFdx(geometry.xyz),dFdy(geometry.xyz))
            let normal=tangent/max(length(tangent),0.0000001)
            let n=normal*sign(dot(normal,self.viewer))
            let a=dx*5.5 let b=dy*5.5
            let p=geometry.xyz
            let nearby=self.occlusion(uv+a,p,n)+self.occlusion(uv-a,p,n)+self.occlusion(uv+b,p,n)+self.occlusion(uv-b,p,n)
            let u=(a+b)*1.65 let v=(a-b)*1.65
            let wide=self.occlusion(uv+u,p,n)+self.occlusion(uv-u,p,n)+self.occlusion(uv+v,p,n)+self.occlusion(uv-v,p,n)
            let shade=1.0-geometry.w*clamp(0.14*nearby+0.09*wide,0.0,0.42)
            var occluded=0.0
            if self.has_shadow>0.5 {occluded=self.cast_shadow(p,n)}
            return vec4(mix(color.xyz*shade*(1.0-0.2*occluded),vec3(1.0,0.56,0.17),outline),1.0)
        }
    }
    mod.widgets.ModelViewportBase=#(ModelViewport::register_widget(vm))
    mod.widgets.ModelViewport=set_type_default() do mod.widgets.ModelViewportBase{
        width:Fill height:Fill draw_shadow:mod.draw.AisleShadow{} draw_surface:mod.draw.AisleSurface{} draw_bg:mod.draw.AisleViewportComposite{}
    }
}

#[derive(Script, ScriptHook, Debug)]
#[repr(C)]
struct DrawShadow {
    #[deref]
    vars: DrawVars,
    #[live]
    projection: Mat4f,
    #[live]
    pose: Vec4f,
    #[live]
    rotation: Vec2f,
    #[live]
    stretch: Vec3f,
    #[live]
    section: f32,
}
#[derive(Script, ScriptHook, Debug)]
#[repr(C)]
struct DrawSurface {
    #[deref]
    vars: DrawVars,
    #[live]
    studio: f32,
    #[live]
    viewer: Vec3f,
    #[live]
    floor_grid: f32,
    #[live]
    projection: Mat4f,
    #[live]
    pose: Vec4f,
    #[live]
    stretch: Vec3f,
    #[live]
    rotation: Vec2f,
    #[live]
    section: f32,
    #[live]
    layer: f32,
    #[live]
    mask: f32,
    #[live]
    placement: f32,
    #[live]
    grid_u: Vec3f,
    #[live]
    grid_v: Vec3f,
    #[live]
    vertex_mode: f32,
    #[live]
    wire: f32,
    /// Robot start footprint drawn on the floor: x, y, heading in radians, and 1 when shown.
    #[live]
    start_pad: Vec4f,
}
impl DrawSurface {
    fn submit(&mut self, cx: &mut CxDraw, geometry: &Geometry) {
        self.vars.geometry_id = Some(geometry.geometry_id());
        if self.vars.can_instance() {
            let area = cx.add_instance(&mut self.vars);
            self.vars.area = cx.update_area_refs(self.vars.area, area);
        }
    }
}
#[derive(Script, ScriptHook, Debug)]
#[repr(C)]
struct DrawComposite {
    #[deref]
    quad: DrawQuad,
    #[live]
    studio: f32,
    #[live]
    has_shadow: f32,
    #[live]
    light_projection: Mat4f,
    #[live]
    viewer: Vec3f,
}

#[derive(Default)]
struct Buffer {
    vertices: Vec<f32>,
    indices: Vec<u32>,
}
impl Buffer {
    fn asset_geometry(cx: &mut Cx, asset: &Asset) -> Option<Geometry> {
        let boxes;
        let mesh = if let Some(authored) = &asset.mesh { authored } else {
            boxes = modeling::collider_mesh(asset);
            &boxes
        };
        if let (Some(_), Some(tess)) = (&asset.mesh, &asset.geometry.tessellation) {
            Self::mesh(mesh, tess, None).upload(cx)
        } else {
            Self::mesh(mesh, &mesh.tessellate().ok()?, None).upload(cx)
        }
    }
    fn upload(self, cx: &mut Cx) -> Option<Geometry> {
        if self.indices.is_empty() {
            return None;
        }
        let geometry = Geometry::new(cx);
        geometry.update(cx, self.indices, self.vertices);
        Some(geometry)
    }
    fn vertex(&mut self, p: [f64; 3], bary: [f32; 3], mask: u8, color: [f32; 4], edges: [f32; 3], finish: SurfaceFinish) {
        self.indices.push((self.vertices.len() / 16) as u32);
        self.vertices.extend(p.map(|v| v as f32));
        self.vertices.push(finish.roughness);
        self.vertices.extend(bary);
        self.vertices.push(mask as f32);
        self.vertices.extend(color);
        self.vertices.extend(edges);
        self.vertices.push(finish.metallic);
    }
    fn flat(&mut self, points: [[f64; 2]; 3], color: [f32; 3]) {
        for [x, y] in points {
            self.vertex(
                [x, y, 0.],
                [0.; 3],
                0,
                [color[0], color[1], color[2], 0.],
                [0.; 3],
                SurfaceFinish::default(),
            );
        }
    }
    fn mesh(mesh: &Mesh, tess: &Tessellation, edit: Option<&Selection>) -> Self {
        let mut buf = Self::default();
        let colors: Vec<_> = mesh
            .faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                let [r, g, b] = f.color.map(|c| f32::from(c) / 255.);
                [
                    r,
                    g,
                    b,
                    if edit.is_some_and(|s| s.contains(&Element::Face(i))) {
                        1.
                    } else {
                        0.
                    },
                ]
            })
            .collect();
        for (&tri, &face) in tess.triangles.iter().zip(&tess.faces) {
            let mut marks = [0.; 3];
            let mut selected_vertices = 0;
            for k in 0..3 {
                let a = tri[(k + 1) % 3];
                let b = tri[(k + 2) % 3];
                if mesh.faces[face]
                    .edges()
                    .any(|(l, r)| (a == l && b == r) || (a == r && b == l))
                {
                    marks[k] = if edit
                        .is_some_and(|s| s.contains(&Element::Edge(a.min(b), a.max(b))))
                        || colors[face][3] > 0.
                    {
                        2.
                    } else {
                        1.
                    };
                }
                if edit.is_some_and(|s| s.contains(&Element::Vertex(tri[k]))) {
                    selected_vertices |= 1 << k;
                }
            }
            for k in 0..3 {
                let mut bary = [0.; 3];
                bary[k] = 1.;
                buf.vertex(
                    mesh.vertices[tri[k]],
                    bary,
                    selected_vertices,
                    colors[face],
                    marks,
                    mesh.faces[face].finish,
                );
            }
        }
        buf
    }
}

struct Instance {
    pin: Revision,
    position: [f64; 3],
    yaw: f64,
    scale: f64,
    stretch: [f64; 3],
    active: bool,
}
impl Instance {
    fn uniforms(&self) -> (Vec4f, Vec2f, Vec3f) {
        let [x, y, z] = self.position.map(|v| v as f32);
        let (s, c) = self.yaw.to_radians().sin_cos();
        let [sx, sy, sz] = self.stretch.map(|v| v as f32);
        (
            vec4(x, y, z, self.scale as f32),
            vec2(c as f32, s as f32),
            vec3(sx, sy, sz),
        )
    }
}
#[derive(Clone, Copy, PartialEq)]
pub(super) struct DropOutline {
    pub lower: [f64; 3],
    pub upper: [f64; 3],
    pub surface: Option<[[f64; 3]; 4]>,
    pub fits: bool,
}

/// One axis the transform handle shows on its own: the Edit Mode tool's axis, or an axis typed
/// during a pointer-following G, R or S.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Constraint {
    /// 0, 1 and 2 are X, Y and Z (the object's own axes when scaling in Object Mode); 3 is the
    /// selection normal.
    pub axis: usize,
    pub direction: [f64; 3],
    /// Which handle to draw for the axis: an arrow, a ring or a scale square.
    pub kind: ActiveTool,
    /// A pointer-following transform also draws the axis as a guide line through the pivot.
    pub modal: bool,
}

const NORMAL_COLOR: [f32; 3] = [0.42, 0.84, 0.93];

#[derive(Default)]
struct Overlays {
    constraint: Option<Constraint>,
    drop_outline: Option<DropOutline>,
    drop_model: Option<(Revision, [f64; 3], bool)>,
    pivot: Option<[f64; 3]>,
    yaw: f64,
    paths: Vec<Vec<[f64; 3]>>,
    markers: Vec<[f64; 3]>,
    registration_gizmo: Option<[f64; 3]>,
}

#[derive(Script, ScriptHook, WidgetRef, WidgetRegister)]
pub struct ModelViewport {
    #[uid]
    uid: WidgetUid,
    #[source]
    source: ScriptObjectRef,
    #[walk]
    walk: Walk,
    #[live]
    draw_surface: DrawSurface,
    #[live]
    draw_shadow: DrawShadow,
    #[rust]
    shadow: Option<RenderTarget>,
    #[rust]
    shadow_dirty: bool,
    #[rust]
    flat: bool,
    #[rust]
    shadows_off: bool,
    #[rust]
    floor_grid_off: bool,
    #[live]
    draw_bg: DrawComposite,
    #[live]
    thumbnail: bool,
    #[rust]
    preview_pin: Option<Revision>,
    #[new]
    pass: DrawPass,
    #[new]
    list: DrawList,
    #[rust]
    area: Area,
    #[rust]
    textures: Option<(Texture, Texture, Texture)>,
    #[rust]
    ground: Option<Geometry>,
    #[rust]
    cache: HashMap<Revision, Option<Geometry>>,
    #[rust]
    objects: Vec<Instance>,
    #[rust]
    draft: Option<Geometry>,
    #[rust]
    editing: bool,
    #[rust]
    tool: ActiveTool,
    #[rust]
    show_wire: bool,
    #[rust]
    start_pad: Option<[f64; 3]>,
    #[rust]
    registration_handles: bool,
    #[rust]
    vertices: bool,
    #[rust]
    camera: Option<Camera>,
    #[rust]
    section: Option<f64>,
    #[rust]
    radius: f64,
    #[rust]
    overlays: Overlays,
    #[rust]
    hot_handle: Option<GizmoPart>,
    #[rust]
    marquee: Option<[[f64; 2]; 2]>,
    #[rust]
    overlay: Option<Geometry>,
}
impl ModelViewport {
    pub(super) fn hover_handle(&mut self, cx: &mut Cx, pixel: Option<[f64; 2]>) -> Option<GizmoPart> {
        let hot = pixel.and_then(|[x, y]| {
            gizmo_hit(self.camera?, self.overlays.pivot?, x, y, self.tool, self.editing, self.overlays.yaw, self.overlays.constraint)
        });
        if self.hot_handle != hot {
            self.hot_handle = hot;
            self.area.redraw(cx);
        }
        hot
    }

    pub(super) fn set_drop_preview(&mut self, cx: &mut Cx, asset: Option<(&Asset, [f64; 3], bool)>, outline: Option<DropOutline>) {
        let model = asset.map(|(asset, position, fits)| {
            let pin = Revision { id: asset.id.clone(), revision: asset.revision };
            self.cache.entry(pin.clone()).or_insert_with(|| Buffer::asset_geometry(cx, asset));
            (pin, position, fits)
        });
        if self.overlays.drop_outline != outline || self.overlays.drop_model != model {
            self.overlays.drop_outline = outline;
            self.overlays.drop_model = model;
            self.area.redraw(cx);
        }
    }

    pub(super) fn set_constraint(&mut self, cx: &mut Cx, constraint: Option<Constraint>) {
        if self.overlays.constraint != constraint {
            self.overlays.constraint = constraint;
            self.area.redraw(cx);
        }
    }

    pub(super) fn set_registration_handles(&mut self, cx: &mut Cx, active: bool) {
        let next = if active { self.start_pad } else { None };
        if self.registration_handles != active || self.overlays.registration_gizmo != next {
            self.registration_handles = active;
            self.overlays.registration_gizmo = next;
            self.area.redraw(cx);
        }
    }

    pub(super) fn set_marquee(&mut self, cx: &mut Cx, rect: Option<[[f64; 2]; 2]>) {
        if self.marquee != rect {
            self.marquee = rect;
            self.area.redraw(cx);
        }
    }

    pub(super) fn set_tool(&mut self, cx: &mut Cx, tool: ActiveTool) {
        if self.tool != tool {
            self.tool = tool;
            self.area.redraw(cx);
        }
    }
    pub(super) fn set_floor_grid(&mut self, cx: &mut Cx, enabled: bool) {
        self.floor_grid_off = !enabled;
        self.area.redraw(cx);
    }
    pub(super) fn set_shadows(&mut self, cx: &mut Cx, enabled: bool) {
        self.shadows_off = !enabled;
        self.area.redraw(cx);
    }
    pub(super) fn set_flat(&mut self, cx: &mut Cx, flat: bool) {
        self.flat = flat;
        self.area.redraw(cx);
    }
    pub(super) fn toggle_wire(&mut self, cx: &mut Cx) -> bool {
        self.show_wire = !self.show_wire;
        self.redraw(cx);
        self.show_wire
    }
    pub(super) fn show_asset(&mut self, cx: &mut Cx, asset: &Asset) {
        if !asset.id.is_empty() && self
            .preview_pin
            .as_ref()
            .is_some_and(|pin| pin.id == asset.id && pin.revision == asset.revision)
        {
            return;
        }
        self.preview_pin = Some(Revision {
            id: asset.id.clone(),
            revision: asset.revision,
        });
        let boxes;
        let mesh = if let Some(mesh) = &asset.mesh {
            mesh
        } else {
            boxes = modeling::collider_mesh(asset);
            &boxes
        };
        self.draft = if let Some(tess) = &asset.geometry.tessellation {
            Buffer::mesh(mesh, tess, None).upload(cx)
        } else {
            mesh.tessellate()
                .ok()
                .and_then(|tess| Buffer::mesh(mesh, &tess, None).upload(cx))
        };
        if self.draft.is_some() {
            self.camera = Some(Camera::for_mesh(mesh));
            let (lo, hi) = mesh.bounds();
            self.radius = (0..3)
                .map(|k| lo[k].abs().max(hi[k].abs()))
                .sum::<f64>()
                .max(1.);
        }
    }

    pub(super) fn scene(
        &mut self,
        cx: &mut Cx,
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        selected: Option<&str>,
        hidden: &HashSet<String>,
        isolated: Option<&str>,
        scale: f64,
        section: Option<f64>,
    ) {
        self.editing = false;
        self.shadow_dirty = true;
        self.draft = None;
        self.vertices = false;
        self.section = section;
        self.objects.clear();
        self.radius = 1.;
        self.overlays = Overlays::default();
        self.start_pad = None;
        let used: HashSet<_> = scene.instances.iter().map(|o| &o.asset).collect();
        self.cache.retain(|k, _| used.contains(k));
        for o in &scene.instances {
            if hidden.contains(&o.id) || isolated.is_some_and(|id| id != o.id) {
                continue;
            }
            let active = Some(o.id.as_str()) == selected;
            if active {
                self.overlays.pivot = (!o.viewport_click_through).then_some(o.position_m);
                self.overlays.yaw = o.yaw_deg;
                if let Some(area) = &o.start_area {
                    if let Ok(c) = scene.start_area_outline(o, area, assets) {
                        self.overlays.paths.push(vec![c[0], c[1], c[2], c[3], c[0]]);
                    }
                }
            }
            if let Some(asset) = assets.get(&o.asset) {
                let extent = asset
                    .geometry
                    .colliders
                    .iter()
                    .map(|b| {
                        (0..3)
                            .map(|k| b.center_m[k].abs() + b.size_m[k] * 0.5)
                            .sum::<f64>()
                    })
                    .fold(0., f64::max);
                let distance = o.position_m.iter().map(|v| v.abs()).sum::<f64>();
                self.radius = self
                    .radius
                    .max(distance + extent * if active { scale } else { 1. });
            }
            let geometry = self.cache.entry(o.asset.clone()).or_insert_with(|| {
                Buffer::asset_geometry(cx, assets.get(&o.asset)?)
            });
            if geometry.is_none() {
                self.overlays.markers.push(o.position_m);
                continue;
            }
            self.objects.push(Instance {
                pin: o.asset.clone(),
                position: o.position_m,
                yaw: o.yaw_deg,
                scale: if active { scale } else { 1. },
                stretch: [1.; 3],
                active,
            });
        }
        if isolated.is_some() {
            return;
        }
        let [x, y, yaw] = scene.registration.robot_xy_yaw;
        // The surface shader paints the start footprint the simulator keeps clear onto the visible floor.
        self.start_pad = Some([x, y, yaw.to_radians()]);
        self.overlays.registration_gizmo = self.registration_handles.then_some([x, y, yaw.to_radians()]);
        self.overlays.markers.extend(
            scene
                .registration
                .fixed_cameras
                .values()
                .map(|p| [p[0], p[1], p[2]]),
        );
    }
    pub(super) fn preview_selected(
        &mut self,
        cx: &mut Cx,
        position: [f64; 3],
        yaw: f64,
        stretch: [f64; 3],
    ) {
        if let Some(instance) = self.objects.iter_mut().find(|o| o.active) {
            self.draft = None;
            instance.position = position;
            instance.yaw = yaw;
            instance.stretch = stretch;
            self.shadow_dirty = true;
            if self.overlays.pivot.is_some() {
                self.overlays.pivot = Some(position);
            }
            self.overlays.yaw = yaw;
            self.area.redraw(cx);
        }
    }
    /// Temporary mesh for the active object only. The revision cache stays shared by its siblings.
    pub(super) fn preview_object_mesh(&mut self, cx: &mut Cx, mesh: &Mesh, tess: &Tessellation) {
        self.draft = Buffer::mesh(mesh, tess, None).upload(cx);
        self.shadow_dirty = true;
        self.area.redraw(cx);
    }
    pub(super) fn mesh_geometry(
        &mut self,
        cx: &mut Cx,
        mesh: &Mesh,
        tess: &Tessellation,
        selection: &Selection,
        mode: Mode,
    ) {
        self.editing = true;
        let (low, high) = mesh.bounds();
        self.radius = (0..3)
            .map(|i| low[i].abs().max(high[i].abs()))
            .sum::<f64>()
            .max(1.);
        self.vertices = mode == Mode::Vertex;
        self.section = None;
        self.draft = Buffer::mesh(mesh, tess, Some(selection)).upload(cx);
    }
    pub(super) fn preview_pivot(&mut self, cx: &mut Cx, pivot: Option<[f64; 3]>) {
        self.overlays.pivot = pivot;
        self.area.redraw(cx);
    }
    pub(super) fn mesh(&mut self, cx: &mut Cx, d: &modeling::Draft) {
        self.mesh_geometry(cx, &d.state.mesh, &d.tess, &d.state.selection, d.mode);
        self.overlays = Overlays::default();
        if let Some(sketch) = &d.sketch {
            let pts: Vec<_> = sketch.iter().map(|v| v.1).collect();
            self.overlays.markers = pts.clone();
            self.overlays.paths.push(pts);
        } else {
            self.overlays.pivot = d.pivot();
        }
    }
    pub(super) fn camera(&mut self, cx: &mut Cx, camera: Camera) {
        self.camera = Some(camera);
        self.area.redraw(cx);
    }
}

// The virtual 800 × 448 camera is a coordinate system. The attachment and strokes
// use the actual widget dimensions and display DPI.
pub(super) fn logical_point(rect: Rect, abs: Vec2d) -> [f64; 2] {
    let scale = (rect.size.x / WIDTH as f64).min(rect.size.y / HEIGHT as f64);
    [
        (abs.x - rect.pos.x - rect.size.x * 0.5) / scale + WIDTH as f64 * 0.5,
        (abs.y - rect.pos.y - rect.size.y * 0.5) / scale + HEIGHT as f64 * 0.5,
    ]
}
/// A constant-screen-size ring in the local axis plane, in camera pixel coordinates.
fn rotation_ring(camera: Camera, pivot: [f64; 3], axis: usize) -> [[f64; 2]; 49] {
    let mut normal = [0.; 3];
    normal[axis] = 1.;
    direction_ring(camera, pivot, normal)
}

/// The rotation ring about a unit direction through the pivot, in viewport pixels.
fn direction_ring(camera: Camera, pivot: [f64; 3], n: [f64; 3]) -> [[f64; 2]; 49] {
    let radius = 36. * camera.homogeneous(pivot)[3] / camera.pixels_per_metre();
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
    let helper = if n[0].abs() < 0.9 { [1., 0., 0.] } else { [0., 1., 0.] };
    let u = cross(n, helper);
    let length = u.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-12);
    let u = u.map(|v| v / length);
    let v = cross(n, u);
    std::array::from_fn(|i| {
        let (s, c) = (i as f64 * std::f64::consts::TAU / 48.).sin_cos();
        let point = std::array::from_fn(|k| pivot[k] + radius * (c * u[k] + s * v[k]));
        let [x, y, _] = camera.project(point);
        [x, y]
    })
}

fn ring_distance(ring: &[[f64; 2]], x: f64, y: f64) -> f64 {
    ring.windows(2).map(|segment| {
        let [a, b] = [segment[0], segment[1]];
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let t = (((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy).max(1e-9)).clamp(0., 1.);
        (x - a[0] - t * dx).hypot(y - a[1] - t * dy)
    }).fold(f64::INFINITY, f64::min)
}

/// Screen origin and tip of the single handle a constraint shows.
fn constraint_handle(camera: Camera, pivot: [f64; 3], c: Constraint, editing: bool, yaw: f64) -> ([f64; 2], [f64; 2]) {
    if c.kind == ActiveTool::Scale && !editing && c.axis < 3 {
        scale_handle(camera, pivot, yaw, c.axis)
    } else if c.axis < 3 {
        camera.handle(pivot, c.axis)
    } else {
        camera.vector_handle(pivot, c.direction)
    }
}

struct CompassTip {
    axis: usize,
    positive: bool,
    pos: [f64; 2],
    depth: f64,
}

fn compass(camera: Camera, width: f64) -> [CompassTip; 6] {
    let mut tips = std::array::from_fn(|i| {
        let axis = i % 3;
        let positive = i < 3;
        let mut direction = [0.; 3];
        direction[axis] = if positive { 1. } else { -1. };
        let [right, up, depth] = camera.view_vector(direction);
        CompassTip {
            axis,
            positive,
            pos: [width - 45. + right * 31.5, 45. - up * 31.5],
            depth,
        }
    });
    tips.sort_by(|a, b| a.depth.total_cmp(&b.depth));
    tips
}

pub(super) fn compass_hit(camera: Camera, width: f64, local: Vec2d) -> Option<(usize, bool)> {
    if (local.x - width + 45.).abs() > 42. || (local.y - 45.).abs() > 42. {
        return None;
    }
    compass(camera, width)
        .into_iter()
        .rev()
        .find(|tip| (local.x - tip.pos[0]).hypot(local.y - tip.pos[1]) <= 10.)
        .map(|tip| {
            // Clicking the face-on axis at the centre flips to its opposite.
            let face_on = camera.view_direction()[tip.axis].abs() > 1. - 1e-8;
            (tip.axis, if face_on { !tip.positive } else { tip.positive })
        })
}

pub(super) fn scale_handle(camera: Camera, pivot: [f64; 3], yaw: f64, axis: usize) -> ([f64; 2], [f64; 2]) {
    let (s, c) = yaw.to_radians().sin_cos();
    camera.direction_handle(pivot, [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]][axis])
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum GizmoPart {
    Axis(usize),
    Plane(usize),
    Uniform,
}

impl GizmoPart {
    pub(super) fn hint(self, tool: ActiveTool) -> &'static str {
        match self {
            Self::Plane(k) => ["Move in YZ · X stays fixed", "Move in XZ · Y stays fixed", "Move in XY · Z stays fixed"][k],
            Self::Axis(k) => match tool {
                ActiveTool::Rotate => ["Rotate about X", "Rotate about Y", "Rotate about Z"][k],
                ActiveTool::Scale => ["Scale along X", "Scale along Y", "Scale along Z"][k],
                _ => ["Move along X", "Move along Y", "Move along Z"][k],
            },
            Self::Uniform => "Scale uniformly",
        }
    }
}

fn move_pad(camera: Camera, pivot: [f64; 3], normal: usize) -> Option<[[f64; 2]; 4]> {
    let (origin, a) = camera.handle(pivot, (normal + 1) % 3);
    let (_, b) = camera.handle(pivot, (normal + 2) % 3);
    let u = [a[0] - origin[0], a[1] - origin[1]];
    let v = [b[0] - origin[0], b[1] - origin[1]];
    let area = (u[0]*v[1] - u[1]*v[0]).abs();
    if area < 1. || area < 0.34 * u[0].hypot(u[1]) * v[0].hypot(v[1]) {
        return None;
    }
    Some([[0.24, 0.24], [0.37, 0.24], [0.37, 0.37], [0.24, 0.37]].map(|[x, y]| {
        std::array::from_fn(|k| origin[k] + x*u[k] + y*v[k])
    }))
}

fn inside_pad(corners: [[f64; 2]; 4], point: [f64; 2]) -> bool {
    let signs = std::array::from_fn::<_, 4, _>(|i| {
        let a = corners[i]; let b = corners[(i + 1) % 4];
        (b[0] - a[0])*(point[1] - a[1]) - (b[1] - a[1])*(point[0] - a[0])
    });
    signs.iter().all(|&n| n >= -0.001) || signs.iter().all(|&n| n <= 0.001)
}

pub(super) fn gizmo_hit(
    camera: Camera,
    pivot: [f64; 3],
    x: f64,
    y: f64,
    tool: ActiveTool,
    editing: bool,
    yaw: f64,
    constraint: Option<Constraint>,
) -> Option<GizmoPart> {
    // As in Blender, Select picks and drags geometry; only Move, Rotate and Scale show a handle.
    if matches!(tool, ActiveTool::Pan | ActiveTool::Orbit | ActiveTool::Select) || camera.homogeneous(pivot)[3] < NEAR_W {
        return None;
    }
    // A constrained handle offers only its own axis.
    if let Some(c) = constraint {
        if c.kind == ActiveTool::Rotate {
            let ring = direction_ring(camera, pivot, c.direction);
            return (ring_distance(&ring, x, y) < 7.).then_some(GizmoPart::Axis(c.axis));
        }
        let (origin, tip) = constraint_handle(camera, pivot, c, editing, yaw);
        let (dx, dy) = (tip[0] - origin[0], tip[1] - origin[1]);
        let length_sq = dx * dx + dy * dy;
        if length_sq < 100. {
            return None;
        }
        let t = ((x - origin[0]) * dx + (y - origin[1]) * dy) / length_sq;
        let u = t.min(1.);
        let distance = (x - origin[0] - u * dx).hypot(y - origin[1] - u * dy);
        let radius = if t >= 0.83 { 8. } else { 4.5 };
        return (t >= 0.27 && distance < radius).then_some(GizmoPart::Axis(c.axis));
    }
    if tool == ActiveTool::Rotate {
        let mut nearest = None;
        let mut best = 7.;
        for axis in if editing { 0..3 } else { 2..3 } {
            for segment in rotation_ring(camera, pivot, axis).windows(2) {
                let [a, b] = [segment[0], segment[1]];
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let t = (((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy).max(1e-9))
                    .clamp(0., 1.);
                let dist = (x - a[0] - t * dx).hypot(y - a[1] - t * dy);
                if dist < best {
                    best = dist;
                    nearest = Some(axis);
                }
            }
        }
        return nearest.map(GizmoPart::Axis);
    }
    if tool == ActiveTool::Scale && !editing {
        let p = camera.project(pivot);
        let mut nearest = None;
        let mut distance = 9.;
        for axis in 0..3 {
            let (a, b) = scale_handle(camera, pivot, yaw, axis);
            let delta = (x-b[0]).hypot(y-b[1]);
            if (a[0]-b[0]).hypot(a[1]-b[1]) > 9. && delta < distance {
                nearest = Some(axis);
                distance = delta;
            }
        }
        if (x-p[0]-16.).hypot(y-p[1]+16.) < distance.min(8.) {
            return Some(GizmoPart::Uniform);
        }
        return nearest.map(GizmoPart::Axis);
    }
    if matches!(tool, ActiveTool::Move | ActiveTool::Select) {
        for normal in 0..3 {
            if move_pad(camera, pivot, normal).is_some_and(|pad| inside_pad(pad, [x, y])) {
                return Some(GizmoPart::Plane(normal));
            }
        }
    }
    camera.handle_at(pivot, x, y).map(GizmoPart::Axis)
}

fn clip_point(size: Vec2d, p: [f64; 3]) -> [f64; 3] {
    let scale = (size.x / WIDTH as f64).min(size.y / HEIGHT as f64);
    [
        (p[0] - WIDTH as f64 * 0.5) * scale * 2. / size.x,
        -(p[1] - HEIGHT as f64 * 0.5) * scale * 2. / size.y,
        p[2],
    ]
}
fn homogeneous_matrix(f: impl Fn([f64; 3]) -> [f64; 4]) -> Mat4f {
    let base = f([0.; 3]);
    let mut m = Mat4f::identity();
    for k in 0..3 {
        let mut u = [0.; 3];
        u[k] = 1.;
        let p = f(u);
        for j in 0..4 {
            m.v[4 * k + j] = (p[j] - base[j]) as f32;
        }
    }
    for k in 0..4 {
        m.v[12 + k] = base[k] as f32;
    }
    m
}
struct ScreenLines {
    size: Vec2d,
    buffer: Buffer,
}
impl ScreenLines {
    fn triangle(&mut self, points: [[f64; 2]; 3], color: [f32; 3]) {
        self.buffer.flat(
            points.map(|[x, y]| [2. * x / self.size.x - 1., 1. - 2. * y / self.size.y]),
            color,
        );
    }
    fn line(&mut self, a: [f64; 2], b: [f64; 2], width: f64, color: [f32; 3]) {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if len < 0.01 {
            return;
        }
        let x = -dy * width / len;
        let y = dx * width / len;
        let p = [a[0] + x, a[1] + y];
        let q = [a[0] - x, a[1] - y];
        let r = [b[0] + x, b[1] + y];
        let s = [b[0] - x, b[1] - y];
        self.triangle([p, q, r], color);
        self.triangle([q, s, r], color);
    }
    fn square(&mut self, [x, y]: [f64; 2], r: f64, color: [f32; 3]) {
        let [a, b, c, d] = [
            [x - r, y - r],
            [x + r, y - r],
            [x - r, y + r],
            [x + r, y + r],
        ];
        self.triangle([a, b, c], color);
        self.triangle([c, b, d], color);
    }
    fn disc(&mut self, c: [f64; 2], r: f64, color: [f32; 3]) {
        let point = |k: usize| {
            let t = k as f64 * std::f64::consts::TAU / 16.;
            [c[0] + r * t.cos(), c[1] + r * t.sin()]
        };
        for k in 0..16 {
            self.triangle([c, point(k), point(k + 1)], color);
        }
    }
}
impl Overlays {
    fn draw(&self, camera: Camera, size: Vec2d, tool: ActiveTool, editing: bool, hot: Option<GizmoPart>, marquee: Option<[[f64; 2]; 2]>) -> Buffer {
        let mut pen = ScreenLines {
            size,
            buffer: Buffer::default(),
        };
        let project = |p| {
            let c = clip_point(size, camera.project(p));
            [(c[0] + 1.) * 0.5 * size.x, (1. - c[1]) * 0.5 * size.y]
        };
        let axis_colors = [[0.92, 0.26, 0.27], [0.44, 0.77, 0.28], [0.24, 0.52, 0.93]];
        let mut segment = |a, b, width, color| {
            if let Some([a, b]) = camera.segment(a, b) {
                let to_screen = |p: [f64; 2]| {
                    let c = clip_point(size, [p[0], p[1], 0.]);
                    [(c[0] + 1.) * 0.5 * size.x, (1. - c[1]) * 0.5 * size.y]
                };
                pen.line(to_screen(a), to_screen(b), width, color);
            }
        };
        for path in &self.paths {
            for pair in path.windows(2) {
                segment(pair[0], pair[1], 1.1, [0.20, 0.69, 0.63]);
            }
        }
        if let Some(outline) = self.drop_outline {
            if let Some(surface) = outline.surface {
                for i in 0..4 {
                    segment(surface[i], surface[(i+1)%4], 1.0, [0.23, 0.73, 0.64]);
                }
            }
            let corner = |i: usize| std::array::from_fn(|k| {
                if i & (1 << k) == 0 { outline.lower[k] } else { outline.upper[k] }
            });
            let color = if outline.fits { [0.35, 0.92, 0.74] } else { [1.0, 0.47, 0.38] };
            for i in 0..8 {
                for bit in [1, 2, 4] {
                    if i & bit == 0 {
                        segment(corner(i), corner(i | bit), 1.8, color);
                    }
                }
            }
        }
        if let Some([rx, ry, yaw]) = self.registration_gizmo {
            let base = [rx, ry, 0.02];
            let tip = [rx + 0.42 * yaw.cos(), ry + 0.42 * yaw.sin(), 0.02];
            // A locator symbol, independent of the robot's physical collision footprint.
            let local = |x: f64, y: f64| [rx + x*yaw.cos() - y*yaw.sin(), ry + x*yaw.sin() + y*yaw.cos(), 0.02];
            let teal = [0.22, 0.80, 0.72];
            let corners = [local(-0.15,-0.12), local(0.15,-0.12), local(0.15,0.12), local(-0.15,0.12)];
            for i in 0..4 { segment(corners[i], corners[(i+1)%4], 1.5, teal); }
            segment(base, tip, 2.2, teal);
            segment(tip, local(0.33, 0.045), 2.0, teal);
            segment(tip, local(0.33, -0.045), 2.0, teal);
            segment(base, local(0., 0.25), 2.0, [0.49, 0.85, 0.38]);
            if camera.homogeneous(base)[3] >= NEAR_W {
                let c = project(base);
                pen.disc(c, 6.0, [0.11, 0.14, 0.16]);
                pen.disc(c, 4.4, [0.22, 0.80, 0.72]);
            }
            if camera.homogeneous(tip)[3] >= NEAR_W {
                let c = project(tip);
                pen.disc(c, 5.4, [0.11, 0.14, 0.16]);
                pen.disc(c, 3.8, [0.50, 0.95, 0.88]);
            }
        }
        for &p in &self.markers {
            if camera.homogeneous(p)[3] < NEAR_W {
                continue;
            }
            let c = project(p);
            if self.registration_gizmo.is_some() {
                pen.disc(c, 5.6, [0.11, 0.14, 0.16]);
                pen.disc(c, 4.1, [0.97, 0.57, 0.17]);
            } else {
                pen.disc(c, 3.5, [0.97, 0.57, 0.17]);
            }
        }
        let scale = (size.x / WIDTH as f64).min(size.y / HEIGHT as f64);
        let screen = |q: [f64; 2]| {
            [(q[0] - WIDTH as f64 * 0.5) * scale + size.x * 0.5, (q[1] - HEIGHT as f64 * 0.5) * scale + size.y * 0.5]
        };
        let transform_tool = matches!(tool, ActiveTool::Move | ActiveTool::Rotate | ActiveTool::Scale);
        let constrained = self.pivot.zip(self.constraint).filter(|(p, c)| {
            camera.homogeneous(*p)[3] >= NEAR_W && (c.modal || transform_tool)
        });
        if let Some((p, c)) = constrained {
            let base = if c.axis < 3 { axis_colors[c.axis] } else { NORMAL_COLOR };
            let color = if hot == Some(GizmoPart::Axis(c.axis)) { [1., 0.86, 0.41] } else { base };
            if c.modal {
                let reach = 60.;
                let a = std::array::from_fn(|k| p[k] - reach * c.direction[k]);
                let b = std::array::from_fn(|k| p[k] + reach * c.direction[k]);
                if let Some([a, b]) = camera.segment(a, b) {
                    let to_screen = |q: [f64; 2]| {
                        let c = clip_point(size, [q[0], q[1], 0.]);
                        [(c[0] + 1.) * 0.5 * size.x, (1. - c[1]) * 0.5 * size.y]
                    };
                    pen.line(to_screen(a), to_screen(b), 1.0, base.map(|v| v * 0.85));
                }
            }
            let origin = project(p);
            if c.kind == ActiveTool::Rotate {
                let ring = direction_ring(camera, p, c.direction);
                for pair in ring.windows(2) {
                    pen.line(screen(pair[0]), screen(pair[1]), 2.0, color);
                }
            } else {
                let (a, b) = constraint_handle(camera, p, c, editing, self.yaw);
                let dir = [b[0] - a[0], b[1] - a[1]];
                let len = dir[0].hypot(dir[1]);
                if len >= 9. {
                    let tip = [origin[0] + dir[0] * scale, origin[1] + dir[1] * scale];
                    pen.line(origin, tip, 2.6, [0.13, 0.14, 0.16]);
                    pen.line(origin, tip, 1.8, color);
                    if c.kind == ActiveTool::Scale {
                        pen.square(tip, 4.2, color);
                    } else {
                        let [dx, dy] = dir.map(|v| v / len);
                        pen.triangle([
                            tip,
                            [tip[0] - dx * 10. - dy * 4.2, tip[1] - dy * 10. + dx * 4.2],
                            [tip[0] - dx * 10. + dy * 4.2, tip[1] - dy * 10. - dx * 4.2],
                        ], color);
                    }
                }
                pen.disc(origin, 2.6, [0.94, 0.95, 0.97]);
            }
        }
        if let Some(p) = self.pivot.filter(|p| camera.homogeneous(*p)[3] >= NEAR_W && constrained.is_none() && transform_tool) {
            let origin = project(p);
            if tool == ActiveTool::Move {
                for (normal, color) in axis_colors.iter().enumerate().rev() {
                    if let Some(pad) = move_pad(camera, p, normal) {
                        let points = pad.map(|q| [(q[0] - WIDTH as f64 / 2.) * scale + size.x / 2.,
                                                  (q[1] - HEIGHT as f64 / 2.) * scale + size.y / 2.]);
                        if hot == Some(GizmoPart::Plane(normal)) {
                            let face = [1., 0.86, 0.41];
                            pen.triangle([points[0], points[1], points[2]], face);
                            pen.triangle([points[0], points[2], points[3]], face);
                        }
                        for i in 0..4 { pen.line(points[i], points[(i+1)%4], 2.4, [0.13, 0.14, 0.16]); }
                        for i in 0..4 { pen.line(points[i], points[(i+1)%4], 1.3, *color); }
                    }
                }
            }
            for (k, base) in axis_colors.iter().enumerate() {
                let color = if hot == Some(GizmoPart::Axis(k)) { &[1., 0.86, 0.41] } else { base };
                if tool == ActiveTool::Rotate {
                    if editing || k == 2 {
                        let ring = rotation_ring(camera, p, k);
                        for pair in ring.windows(2) {
                            pen.line(screen(pair[0]), screen(pair[1]), 1.7, *color);
                        }
                    }
                    continue;
                }
                if tool == ActiveTool::Scale && !editing {
                    if k == 0 {
                        let tip = [origin[0] + 16. * scale, origin[1] - 16. * scale];
                        let c = if hot == Some(GizmoPart::Uniform) { [1., 0.96, 0.76] } else { [0.94, 0.83, 0.54] };
                        pen.line(origin, tip, 1.3, c);
                        pen.square(tip, 4., c);
                    }
                }
                let (a, b) = if tool == ActiveTool::Scale && !editing {
                    scale_handle(camera, p, self.yaw, k)
                } else {
                    camera.handle(p, k)
                };
                let dir = [b[0] - a[0], b[1] - a[1]];
                let len = dir[0].hypot(dir[1]);
                if len < 9. {
                    continue;
                }
                let tip = [origin[0] + dir[0] * scale, origin[1] + dir[1] * scale];
                pen.line(origin, tip, 3.0, [0.13, 0.14, 0.16]);
                pen.line(origin, tip, 2.0, *color);
                if tool == ActiveTool::Scale {
                    pen.square(tip, 3.7, *color);
                    continue;
                }
                let [dx, dy] = dir.map(|v| v / len);
                pen.triangle(
                    [
                        tip,
                        [tip[0] - dx * 10. - dy * 4.4, tip[1] - dy * 10. + dx * 4.4],
                        [tip[0] - dx * 10. + dy * 4.4, tip[1] - dy * 10. - dx * 4.4],
                    ],
                    *color,
                );
            }
        }
        let centre = [size.x - 45., 45.];
        for endpoint in compass(camera, size.x) {
            let k = endpoint.axis;
            let tip = endpoint.pos;
            let c = axis_colors[k];
            let outline = [0.10, 0.11, 0.13];
            if !endpoint.positive {
                pen.disc(tip, 6.9, outline);
                pen.disc(tip, 6.1, c);
                pen.disc(tip, 4.4, [0.19, 0.20, 0.22]);
                continue;
            }
            pen.line(centre, tip, 1.7, c);
            pen.disc(tip, 9.5, outline);
            pen.disc(tip, 8.6, c);
            let strokes: &[[f64; 4]] = match k {
                0 => &[[-2.8,-4.,2.8,4.], [-2.8,4.,2.8,-4.]],
                1 => &[[-3.,-4.,0.,0.], [3.,-4.,0.,0.], [0.,0.,0.,4.]],
                _ => &[[-3.,-4.,3.,-4.], [3.,-4.,-3.,4.], [-3.,4.,3.,4.]],
            };
            for &[x1,y1,x2,y2] in strokes {
                pen.line([tip[0]+x1,tip[1]+y1], [tip[0]+x2,tip[1]+y2], 1.7, outline);
            }
        }
        if let Some([[x0, y0], [x1, y1]]) = marquee.filter(|_| editing) {
            let corners = [[x0,y0], [x1,y0], [x1,y1], [x0,y1]].map(|[x,y]| {
                let p = clip_point(size,[x,y,0.]);
                [(p[0]+1.)*size.x*0.5, (1.-p[1])*size.y*0.5]
            });
            for i in 0..4 {
                let (a, b) = (corners[i], corners[(i+1)%4]);
                pen.line(a, b, 1.6, [0.04,0.06,0.09]);
                pen.line(a, b, 0.8, [0.68,0.84,1.]);
            }
        }
        pen.buffer
    }
}
impl WidgetNode for ModelViewport {
    fn widget_uid(&self) -> WidgetUid {
        self.uid
    }
    fn area(&self) -> Area {
        self.area
    }
    fn walk(&mut self, _: &mut Cx) -> Walk {
        self.walk
    }
    fn redraw(&mut self, cx: &mut Cx) {
        self.area.redraw(cx);
    }
}
impl Widget for ModelViewport {
    fn handle_event(&mut self, _: &mut Cx, _: &Event, _: &mut Scope) {}
    fn draw_walk(&mut self, cx: &mut Cx2d, _: &mut Scope, walk: Walk) -> DrawStep {
        let rect = cx.walk_turtle_with_area(&mut self.area, walk);
        if rect.size.x <= 1. || rect.size.y <= 1. {
            return DrawStep::done();
        }
        // An orthogonal camera looking along the studio key light. Both passes use the same transform.
        let radius = self.radius.max(1.) * 1.05;
        let projection = homogeneous_matrix(|[x, y, z]| {
            [
                (0.8 * x - 0.6 * y) / radius,
                (0.48 * x + 0.64 * y + 0.6 * z) / radius,
                0.5 - (-0.36 * x - 0.48 * y + 0.8 * z) * 0.48 / radius,
                1.,
            ]
        });
        let has_shadow = !self.shadows_off
            && !self.flat
            && !self.thumbnail
            && !self.editing
            && !self.objects.is_empty();
        if has_shadow && (self.shadow_dirty || self.shadow.is_none()) {
            let map = self
                .shadow
                .get_or_insert_with(|| RenderTarget::new(cx, "AISLE scene shadows"));
            if map.ensure(cx, (1024, 1024), RenderTargetFormat::Rgba16f) {
                // Orbit and pan reuse the world-space map between geometry edits.
                map.texture.set_transient(cx, false);
                let depth = map.depth(cx);
                map.pass
                    .set_depth_texture(cx, &depth, DrawPassClearDepth::ClearWith(1.));
            }
            map.begin(cx, vec4(1., 0., 0., 1.));
            let shadow = &mut self.draw_shadow;
            shadow.projection = projection;
            shadow.section = self.section.unwrap_or(f64::from(f32::MAX)) as f32;
            for o in &self.objects {
                let preview = self.draft.as_ref().filter(|_| o.active);
                if let Some(geometry) = preview.or_else(|| self.cache.get(&o.pin)?.as_ref()) {
                    let (pose, rotation, stretch) = o.uniforms();
                    shadow.pose = pose;
                    shadow.rotation = rotation;
                    shadow.stretch = stretch;
                    shadow.vars.geometry_id = Some(geometry.geometry_id());
                    if shadow.vars.can_instance() {
                        let area = cx.add_instance(&mut shadow.vars);
                        shadow.vars.area = cx.update_area_refs(shadow.vars.area, area);
                    }
                }
            }
            map.end(cx);
            self.shadow_dirty = false;
        }
        let initialize = self.textures.is_none();
        let (color, positions, depth) = self.textures.get_or_insert_with(|| {
            (
                Texture::new_with_format(
                    cx,
                    TextureFormat::RenderBGRAu8 {
                        size: TextureSize::Auto,
                        initial: true,
                    },
                ),
                Texture::new_with_format(
                    cx,
                    TextureFormat::RenderRGBAf16 {
                        size: TextureSize::Auto,
                        initial: true,
                    },
                ),
                Texture::new_with_format(
                    cx,
                    TextureFormat::DepthD32 {
                        size: TextureSize::Auto,
                        initial: true,
                    },
                ),
            )
        });
        self.pass.set_size(cx, rect.size);
        if initialize {
            self.pass.set_color_texture(
                cx,
                color,
                DrawPassClearColor::ClearWith(vec4(0.15, 0.157, 0.166, 1.)),
            );
            self.pass.add_color_texture(
                cx,
                positions,
                DrawPassClearColor::ClearWith(vec4(0., 0., 0., 0.)),
            );
            self.pass
                .set_depth_texture(cx, depth, DrawPassClearDepth::ClearWith(1.));
        }
        cx.make_child_pass(&self.pass);
        cx.begin_pass(&self.pass, None);
        self.list.begin_always(cx);
        let camera = self.camera.unwrap_or_else(|| Camera::new([6., 4.], false));
        let surface = &mut self.draw_surface;
        let [vx, vy, vz] = camera.view_direction().map(|v| v as f32);
        surface.viewer = vec3(vx, vy, vz);
        surface.studio = if self.flat { 0. } else { 1. };
        surface.placement = 0.;
        surface.floor_grid = if !self.floor_grid_off && !self.editing && !self.thumbnail {
            1.
        } else {
            0.
        };
        surface.start_pad = match self.start_pad.filter(|_| !self.editing && !self.thumbnail) {
            Some([x, y, heading]) => vec4(x as f32, y as f32, heading as f32, 1.),
            None => vec4(0., 0., 0., 0.),
        };
        if !self.thumbnail {
            let colors = [
                vec3(0.40, 0.22, 0.23),
                vec3(0.21, 0.34, 0.25),
                vec3(0.24, 0.33, 0.48),
            ];
            let [u, v] = camera.grid_axes();
            surface.grid_u = colors[u];
            surface.grid_v = colors[v];
            if self.ground.is_none() {
                let mut g = Buffer::default();
                g.flat([[-1., -1.], [3., -1.], [-1., 3.]], [0.; 3]);
                self.ground = g.upload(cx);
            }
            surface.projection = homogeneous_matrix(|[x, y, _]| {
                let p = logical_point(
                    rect,
                    dvec2(
                        rect.pos.x + (x + 1.) * 0.5 * rect.size.x,
                        rect.pos.y + (1. - y) * 0.5 * rect.size.y,
                    ),
                );
                let [u, v, w] = camera.grid_coordinates(p[0], p[1]);
                [u, v, w, 1.]
            });
            surface.layer = 1.;
            surface.submit(cx, self.ground.as_ref().unwrap());
        }
        let fit = (rect.size.x / WIDTH as f64).min(rect.size.y / HEIGHT as f64);
        let depth_scale = 0.48 / (self.radius + camera.project([0.; 3])[2].abs() + 1.);
        surface.projection = homogeneous_matrix(|p| {
            let [x, y, depth, w] = camera.homogeneous(p);
            [
                (x - WIDTH as f64 * 0.5 * w) * 2. * fit / rect.size.x,
                (HEIGHT as f64 * 0.5 * w - y) * 2. * fit / rect.size.y,
                if camera.is_perspective() {
                    w - NEAR_W
                } else {
                    0.5 - depth * depth_scale
                },
                w,
            ]
        });
        surface.wire = if self.editing || self.show_wire {
            1.
        } else {
            0.
        };
        surface.layer = 0.;
        surface.section = self.section.unwrap_or(f64::from(f32::MAX)) as f32;
        surface.vertex_mode = if self.vertices { 1. } else { 0. };
        if self.editing || self.thumbnail {
            if let Some(geom) = &self.draft {
                surface.pose = vec4(0., 0., 0., 1.);
                surface.stretch = vec3(1., 1., 1.);
                surface.rotation = vec2(1., 0.);
                surface.mask = 1.;
                surface.submit(cx, geom);
            }
        } else {
            for o in &self.objects {
                let preview = self.draft.as_ref().filter(|_| o.active);
                if let Some(geom) = preview.or_else(|| self.cache.get(&o.pin)?.as_ref()) {
                    (surface.pose, surface.rotation, surface.stretch) = o.uniforms();
                    surface.mask = if o.active { 0.4 } else { 1. };
                    surface.submit(cx, geom);
                }
            }
            if let Some((pin, position, fits)) = &self.overlays.drop_model {
                if let Some(Some(geometry)) = self.cache.get(pin) {
                    let [x, y, z] = position.map(|v| v as f32);
                    surface.pose = vec4(x, y, z, 1.);
                    surface.rotation = vec2(1., 0.);
                    surface.stretch = vec3(1., 1., 1.);
                    surface.mask = 1.;
                    surface.placement = if *fits { 1. } else { 2. };
                    surface.submit(cx, geometry);
                    surface.placement = 0.;
                }
            }
        }
        if !self.thumbnail {
            self.overlay = self
                .overlays
                .draw(camera, rect.size, self.tool, self.editing, self.hot_handle, self.marquee)
                .upload(cx);
            if let Some(geom) = &self.overlay {
                surface.layer = 2.;
                surface.submit(cx, geom);
            }
        }
        self.list.end(cx);
        cx.end_pass(&self.pass);
        let [x, y, z] = camera.view_direction().map(|v| v as f32);
        self.draw_bg.viewer = vec3(x, y, z);
        self.draw_bg.draw_vars.set_texture(0, color);
        self.draw_bg.draw_vars.set_texture(1, positions);
        let texture = self
            .shadow
            .as_ref()
            .map(|map| &map.texture)
            .unwrap_or(positions);
        self.draw_bg.draw_vars.set_texture(2, texture);
        self.draw_bg.has_shadow = if has_shadow { 1. } else { 0. };
        self.draw_bg.light_projection = projection;
        self.draw_bg.studio = if self.flat { 0. } else { 1. };
        self.draw_bg.draw_abs(cx, rect);
        cx.set_pass_area(&self.pass, self.draw_bg.area());
        DrawStep::done()
    }
}
