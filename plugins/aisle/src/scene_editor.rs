use dorobot_studio_core::{
    i18n, runtime,
    survey::{
        Survey,
        asset::Asset,
        scene::{
            Registration, Revision, Scene, SceneEditor, StartArea,
            validation::{DropPlacement, Support},
            viewport::{Camera, HEIGHT, NEAR_W, WIDTH, pick_component, pick_object},
        },
    },
    ui::frame::theme_rgb,
};
use dorobot_studio_plugin::*;
use std::collections::HashMap;
mod agents;
mod context_menu;
pub(crate) mod gpu;
use gpu::ModelViewportWidgetExt;
mod modeling;
mod photo;
mod rules;
mod templates;
mod tabletop;

#[derive(Clone, Copy)]
pub(super) enum PhotoMapStage {
    Recognizing,
    Building { done: usize, total: usize },
    Saving { total: usize },
}
mod workcell;
mod workspace;
use dorobot_studio_core::survey::scene::agent_edit::{EditSource, changed_ids};
use workspace::ActiveTool;

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.SceneEditorPaneBase = #(SceneEditorPane::register_widget(vm))
    let Panel = SolidView{draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF))}
    let Row = View{width:Fill height:Fit flow:Right spacing:4 align:Align{y:0.5}}
    let Txt = Label{padding:0 margin:0 draw_text.color:#(theme_rgb(0xE2E5EC, 0x232933)) draw_text.text_style.font_size:10.5}
    let Heading=Txt{draw_text +: {color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}
    let KeyCap=mod.widgets.ux.KeyCap{}
    let KeyName=mod.widgets.ux.KeyName{}
    let Hint=mod.widgets.ux.StatusHint{margin:Inset{right:6}}
    let Caption = Txt{width:Fill max_lines:3 draw_text.color:#(theme_rgb(0xC8CDD6, 0x4B525E))}
    let Tool = ButtonFlat{height:26 min_height:0 margin:0 padding:Inset{left:8 right:8 top:2 bottom:2}
        draw_bg +: {
            color:#(theme_rgb(0x2B2E35, 0xEEF1F6))
            light:uniform(mod.widgets.ux.LIGHT)
            active:instance(0.0)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                let acc=mix(#x0A84FF,#x007AFF,self.light)
                let hov=mix(#x363A45,#xE2E7F0,self.light)
                sdf.fill(mix(mix(self.color,acc,self.active),hov,self.hover*0.65*(1.0-self.active)))
                return sdf.result
            }
        }
        draw_text +: {
            color:#(theme_rgb(0xE5E7EC, 0x232933))
            light:uniform(mod.widgets.ux.LIGHT)
            get_color:fn(){return mix(self.color,mix(#x7E8490,#x8E8E93,self.light),self.disabled)}
            text_style.font_size:10.5
        }}
    let Command = Tool{
        draw_icon.color:#(theme_rgb(0xE3E7EB, 0x3A414D))
        draw_bg +: {pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
            let acc=mix(#x0A84FF,#x007AFF,self.light)
            let hov=mix(#x363A45,#xE2E7F0,self.light)
            let edge=mix(#x3E424B,#xD1D1D6,self.light)
            let face=mix(mix(self.color,acc,self.active),hov,self.hover*0.65*(1.0-self.active))
            sdf.fill_keep(face) sdf.stroke(mix(edge,acc,max(self.focus,self.active)),1.0)
            return sdf.result
        }}}
    let ContextItem = Tool{width:Fill height:26 align:Align{x:0 y:0.5} padding:Inset{left:10 right:10}
        draw_bg +:{color:#(theme_rgb(0x23252A, 0xFFFFFF)) pixel:fn(){return mix(self.color,mix(#x19334D,#xE5F0FF,self.light),max(self.hover,self.active))}}
        draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style.font_size:10.5}}
    let Primary = Command{
        draw_bg +:{
            color:#(theme_rgb(0x0A84FF, 0x007AFF))
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                let press=mix(#x0066CC,#x0055B8,self.light)
                let dis=mix(#x2B2E35,#xE5E5EA,self.light)
                let face=mix(self.color,press,max(self.down,self.hover*0.35))
                sdf.fill_keep(mix(face,dis,self.disabled))
                sdf.stroke(mix(vec4(0.0,0.0,0.0,0.0),#xAFD6FF,self.focus),1.2)
                return sdf.result
            }
        }
        draw_text +:{
            color:#xFFFFFF
            get_color:fn(){return mix(#xFFFFFF,mix(#x7E8490,#x636366,self.light),self.disabled)}
            text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}
        }
    }
    let Field = TextInput{width:Fill height:26 min_height:0 margin:0 padding:Inset{left:7 right:6 top:3 bottom:3}
        draw_bg +: {
            light:uniform(mod.widgets.ux.LIGHT)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                let base=mix(#x1A1C21,#xFFFFFF,self.light)
                let hov=mix(#x22252C,#xF7F9FC,self.light)
                let edge=mix(#x3A3E48,#xC7CCD4,self.light)
                let acc=mix(#x0A84FF,#x007AFF,self.light)
                sdf.fill_keep(mix(base,hov,self.hover*0.65))
                sdf.stroke(mix(edge,acc,self.focus),1.0)
                return sdf.result
            }
        }
        draw_text +: {color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) get_color:fn(){return self.color} text_style.font_size:10.5}}
    let EditorPopup = PopupMenuFlat{
        width:Fit{max:FitBound.Rel{base:Base.Full factor:0.94}} padding:4
        draw_bg +:{
            light:uniform(mod.widgets.ux.LIGHT)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.,self.rect_size.y-1.,4.)
                sdf.fill_keep(mix(#x23252A,#xFFFFFF,self.light)) sdf.stroke(mix(#x626870,#xC5CBD3,self.light),1.) return sdf.result
            }
        }
        menu_item:PopupMenuItem{
            height:26 padding:Inset{left:10 right:12} margin:0
            draw_bg +:{
                light:uniform(mod.widgets.ux.LIGHT)
                pixel:fn(){
                    let base=mix(#x23252A,#xFFFFFF,self.light)
                    let act=mix(#x19334D,#xE5F0FF,self.light)
                    let hov=mix(#x1F4063,#xD8EAFF,self.light)
                    return mix(mix(base,act,self.active),hov,self.hover)
                }
            }
            draw_icon.color:#(theme_rgb(0xE4E8EE, 0x3A414D))
            draw_text +:{
                color:#(theme_rgb(0xF0F2F6, 0x1C1C1E))
                color_active:#(theme_rgb(0xFFFFFF, 0x0066CC))
                color_hover:#(theme_rgb(0xFFFFFF, 0x0055B8))
                color_disabled:#(theme_rgb(0x7E8490, 0x8E8E93))
                text_style:mod.widgets.ux.FONT_REGULAR{font_size:10.5}}
        }
    }
    let Choice = DropDownFlat{popup_menu:EditorPopup{} popup_menu_position:#(dorobot_studio_plugin::drop_down::PopupMenuPosition::BelowInput)
        width:Fill height:26 draw_text +:{max_lines:1 text_overflow:Ellipsis} min_height:0 margin:0
        draw_bg +: {
            light:uniform(mod.widgets.ux.LIGHT)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                let base=mix(#x2B2E35,#xFFFFFF,self.light)
                let hov=mix(#x343842,#xF2F5FA,self.light)
                let edge=mix(#x3E424B,#xD1D1D6,self.light)
                let acc=mix(#x0A84FF,#x007AFF,self.light)
                sdf.fill_keep(mix(base,hov,self.hover))
                sdf.stroke(mix(edge,acc,max(self.focus,self.active)),1.0)
                let x=self.rect_size.x-11.0
                let y=self.rect_size.y*0.5
                sdf.move_to(x-3.0,y-1.4) sdf.line_to(x,y+1.4) sdf.line_to(x+3.0,y-1.4)
                sdf.stroke(mix(#xC8CDD6,#x555D6A,self.light),1.2)
                return sdf.result
            }
        }
        draw_text +: {color:#(theme_rgb(0xF0F2F6, 0x1C1C1E)) get_color:fn(){return self.color} text_style.font_size:10.5}}
    let Menu=Choice{width:56 height:26 padding:Inset{left:7 right:3 top:2 bottom:2}
        draw_bg +: {pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
            sdf.fill(mix(mix(#x202227,#xF6F7F9,self.light),mix(#x30343E,#xE5E9F0,self.light),self.hover))
            return sdf.result
        }}
        draw_text +: {color:#(theme_rgb(0xF0F2F6, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}
    let Group = View{width:Fill height:Fit flow:Down spacing:5}
    let Strip = Panel{width:Fill height:28 flow:Right align:Align{y:0.5} padding:Inset{left:7 right:7} spacing:5 draw_bg.color:#(theme_rgb(0x282B31, 0xEEF1F6))}
    let Glyph = Command{text:"" width:28 height:26 min_height:0 margin:0 padding:0 spacing:0
        align:Align{x:0.5 y:0.5} icon_walk:Walk{width:16 height:16} draw_bg.color:#(theme_rgb(0x282B31, 0xFFFFFF)) draw_icon.color:#(theme_rgb(0xE3E7EB, 0x3A414D))}
    let ShelfTool = Glyph{width:Fill height:32 flow:Right spacing:0 padding:0 align:Align{x:0.5 y:0.5}
        icon_walk:Walk{width:20 height:20} draw_icon.color:#(theme_rgb(0xE3E6EB, 0x2C3340))
        draw_bg +:{pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
            let idle=mix(#x23252A,#xFFFFFF,self.light)
            let acc=mix(#x0A84FF,#x007AFF,self.light)
            let hov=mix(#x343842,#xE5F0FF,self.light)
            sdf.fill_keep(mix(mix(idle,acc,self.active),hov,self.hover*0.75*(1.0-self.active)))
            sdf.stroke(mix(idle,mix(#x64B5FF,#x0066CC,self.light),max(self.active,self.focus)),1.0)
            return sdf.result
        }}
        draw_text +:{color:#(theme_rgb(0xF3F5F8, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:9}}}
    let Rail = Tool{draw_bg.color:#(theme_rgb(0x282B31, 0xEEF1F6)) width:48 height:44 padding:Inset{top:2 bottom:2}
        flow:Down spacing:2 align:Align{x:0.5 y:0.5} icon_walk:Walk{width:20 height:20}
        draw_text +: {text_style:mod.widgets.ux.FONT_MEDIUM{font_size:8.5} color:#(theme_rgb(0xE5E7EC, 0x232933))}
        draw_icon.color:#(theme_rgb(0xE2E6EB, 0x3A414D))}
    let ContextTab = Rail{width:46 height:42 spacing:2 padding:Inset{left:2 right:1 top:3 bottom:2} draw_bg.color:#(theme_rgb(0x1E2025, 0xEAECEF)) icon_walk:Walk{width:16 height:16}
        draw_bg +: {
            pixel: fn() {
                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 4.0)
                let soft = mix(#x19334D, #xDCEBFF, self.light)
                let hov = mix(#x2B2F39, #xE2E7F0, self.light)
                let acc = mix(#x0A84FF, #x007AFF, self.light)
                let face = mix(mix(self.color, soft, self.active), hov, self.hover * 0.65 * (1.0 - self.active))
                sdf.fill_keep(face)
                sdf.stroke(mix(vec4(0.0, 0.0, 0.0, 0.0), acc, max(self.focus, self.active * 0.45)), 1.0)
                sdf.rect(0.5, 5.0, 3.0, self.rect_size.y - 10.0)
                sdf.fill(mix(vec4(acc.xyz, 0.0), acc, self.active))
                return sdf.result
            }
        }
        draw_text +:{color:#(theme_rgb(0xD6DBE4, 0x232933)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:8.5}}}
    let Measure = mod.widgets.ux.ScrubField{}
    let VectorRow = Row{spacing:4 align:Align{y:0.5}
        caption := Txt{width:Fit min_width:56 margin:0 max_lines:1 draw_text.color:#(theme_rgb(0xC8CDD6, 0x4B525E)) draw_text.text_style.font_size:9.5}}
    let AxisTriplet = View{width:Fill height:Fit flow:Right spacing:2}
    let AxisValue = Measure{arrow_zone:5 pad:3 join:ValueInputJoin.Both}
    let MetricAxis = AxisValue{suffix:"" join:ValueInputJoin.None draw_bg +:{color:#(theme_rgb(0x2B2E35, 0xEEF1F6)) color_hover:#(theme_rgb(0x363A45, 0xE2E7F0))}}
    let VectorUnit = Txt{width:14 max_lines:1 draw_text.color:#(theme_rgb(0xC8CDD6, 0x4B525E)) draw_text.text_style.font_size:9.5}
    let VectorLabel = Txt{max_lines:1 draw_text.color:#(theme_rgb(0xC8CDD6, 0x4B525E)) draw_text.text_style.font_size:9.5}
    let InspectorSection = mod.widgets.ux.InspectorSection{}
    let SectionTitle = mod.widgets.ux.SectionTitle{}
    let SectionBody = Group{padding:7 spacing:6}
    let Entry = Tool{width:Fill height:24 label_walk:Walk{width:Fill height:Fit} draw_text +:{max_lines:1 text_overflow:Ellipsis text_style.font_size:10} align:Align{x:0. y:0.5} padding:Inset{left:4 right:4} draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF))}
    let Disclosure = Entry{width:18 height:24 text:"" padding:0 align:Align{x:0.5 y:0.5}
        icon_walk:Walk{width:12 height:12} draw_icon.color:#(theme_rgb(0xB8BEC9, 0x555D6A)) draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF))}
    let Component = Command{height:24 width:26 align:Align{x:0.5 y:0.5} padding:0
        icon_walk:Walk{width:14 height:14} draw_icon.color:#(theme_rgb(0xDBE3EB, 0x3A414D))}
    let AssetSlot = View{width:Fill height:104 flow:Overlay
        card := Panel{width:Fill height:Fill flow:Down padding:2 spacing:1 draw_bg.color:#(theme_rgb(0x2B2E35, 0xF2F4F8))
            preview := ModelViewport{width:Fill height:Fill thumbnail:true}
            title := Entry{height:24 draw_bg.color:#(theme_rgb(0x2B2E35, 0xF2F4F8))}
        }}
    let Eye = Tool{text:"" width:24 height:24 padding:0 align:Align{x:0.5 y:0.5} draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF)) icon_walk:Walk{width:16 height:16} draw_icon.color:#(theme_rgb(0xD8DDE6, 0x4B525E))}
    let PickToggle = Eye{width:20 icon_walk:Walk{width:13 height:13} draw_icon.color:#(theme_rgb(0x9CA5AE, 0x6E7480))}
    let TreeIndent = View{width:2 height:24}
    let TreeGuide = SolidView{width:16 height:24 draw_bg +:{light:uniform(mod.widgets.ux.LIGHT) pixel:fn(){
        let p=self.pos*self.rect_size
        let vertical=1.0-smoothstep(0.45,1.0,abs(p.x-7.0))
        let branch=step(7.0,p.x)*(1.0-smoothstep(0.45,1.0,abs(p.y-self.rect_size.y*0.5)))
        let alpha=0.62*max(vertical,branch)
        let c=mix(#x76808A,#xA0A8B5,self.light)
        return vec4(c.xyz*alpha,alpha)
    }}}
    let TreeRow = SolidView{width:Fill height:24 flow:Right spacing:2 align:Align{y:0.5} padding:Inset{left:0 right:13} draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF))
        row_marker := SolidView{width:3 height:Fill draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF))} indent := TreeIndent{}
        branch := Disclosure{a11y_name:"Expand geometry" draw_icon.svg:crate_resource("self:resources/modeling/disclosure-closed.svg")}
        branch_open := Disclosure{visible:false a11y_name:"Collapse geometry" draw_icon.svg:crate_resource("self:resources/modeling/disclosure-open.svg")}
        branch_space := View{visible:false width:18 height:24}
        type_icon := Icon{width:17 height:17 icon_walk:Walk{width:15 height:15} draw_icon +: {svg:crate_resource("self:resources/modeling/mesh.svg") color:#(theme_rgb(0xF1AD68, 0xC97A24))}}
        solid_icon := Icon{visible:false width:17 height:17 icon_walk:Walk{width:15 height:15} draw_icon +:{svg:crate_resource("self:resources/modeling/object.svg") color:#(theme_rgb(0xDEB078, 0xB87324))}}
        object := Entry{draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF)) draw_text.text_style.font_size:10}
        allow_pick := PickToggle{a11y_name:"Let viewport clicks pass through this object" draw_icon.svg:crate_resource("self:resources/modeling/select.svg")}
        skip_pick := PickToggle{visible:false a11y_name:"Enable viewport selection" draw_icon +:{svg:crate_resource("self:resources/modeling/click-through.svg") color:#(theme_rgb(0xFFBC71, 0xC77000))}}
        eye := Eye{a11y_name:"Hide object" draw_icon.svg:crate_resource("self:resources/modeling/eye.svg")}
        eye_closed := Eye{visible:false a11y_name:"Show object" draw_icon.svg:crate_resource("self:resources/modeling/hidden.svg")}}
    let MutedRow = TreeRow{object +:{draw_text.color:#(theme_rgb(0x8E95A0, 0x8E95A0))} type_icon +:{draw_icon.color:#(theme_rgb(0x9E8C78, 0xA89885))}}
    let ActiveRow = TreeRow{
        draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))
        branch +:{draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))}
        branch_open +:{draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))}
        row_marker +: {width:4 draw_bg.color:#(theme_rgb(0x0A84FF, 0x007AFF))}
        type_icon +:{draw_icon.color:#(theme_rgb(0xFFE0A1, 0xC97A24))}
        solid_icon +:{draw_icon.color:#(theme_rgb(0xFFE0A1, 0xB87324))}
        object +: {draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF)) draw_text +: {color:#(theme_rgb(0xFFFFFF, 0x0055B8)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10}}}
        allow_pick +:{draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF)) draw_icon.color:#(theme_rgb(0xDAE2ED, 0x0066CC))}
        skip_pick +:{draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))}
        eye +: {draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))}
        eye_closed +: {draw_bg.color:#(theme_rgb(0x19334D, 0xE5F0FF))}}
    mod.widgets.SceneEditorPane = set_type_default() do mod.widgets.SceneEditorPaneBase{
        width:Fill height:Fill flow:Down spacing:1 show_bg:true draw_bg +: { light:uniform(mod.widgets.ux.LIGHT) pixel:fn(){return mix(#x18191D,#xE5E7EC,self.light)} }
        header_stack := Panel{width:Fill height:Fit flow:Down spacing:1 draw_bg.color:#(theme_rgb(0x141519, 0xDCE0E8))
        modeling_header := Strip{height:34 padding:Inset{left:8 right:12} spacing:4 draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9))
            project_group := SolidView{width:Fit height:Fit flow:Right spacing:4 align:Align{y:0.5} draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9))
            focus_editor := Tool{text:"Fullscreen" a11y_name:"Toggle fullscreen modeling workspace" draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9)) draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:11}}}
            SolidView{width:1 height:18 draw_bg.color:#(theme_rgb(0x363942, 0xD1D1D6))}
            file_menu := Menu{width:44 labels:["File" "Scene library…" "Open scene file…" "Save scene" "Save As…" "Import 3D model…" "Room from photo…"]}
            Icon{width:16 height:16 icon_walk:Walk{width:14 height:14} draw_icon +:{svg:crate_resource("self:resources/modeling/collection.svg") color:#(theme_rgb(0xD4C19E, 0x9E7E46))}}
            doc_name := Choice{width:220 height:26 padding:Inset{left:8 right:20} draw_text +:{text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5} color:#(theme_rgb(0xF5F5F7, 0x1C1C1E))}}
            save := Glyph{width:28 height:26 a11y_name:"Save scene" draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9)) draw_icon.svg:crate_resource("self:resources/modeling/save.svg")}
            mode_switch := Choice{width:148 height:26 padding:Inset{left:8 right:20}
                labels:["Object Mode" "Edit Mode"]
                icons:[crate_resource("self:resources/modeling/object.svg") crate_resource("self:resources/modeling/edit-mode.svg")]
                icon_walk:Walk{width:14 height:14 margin:Inset{right:5}} draw_icon.color:#(theme_rgb(0xE9ECEF, 0x232933))
                draw_bg +:{pixel:fn(){
                    let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                    sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.)
                    let base=mix(#x2B2E35,#xFFFFFF,self.light)
                    let hov=mix(#x363A45,#xEEF3FA,self.light)
                    let edge=mix(#x4A4F5C,#xC5CBD3,self.light)
                    let acc=mix(#x0A84FF,#x007AFF,self.light)
                    sdf.fill_keep(mix(base,hov,self.hover)) sdf.stroke(mix(edge,acc,self.focus),1.)
                    let x=self.rect_size.x-12.5 let y=self.rect_size.y*0.5
                    sdf.move_to(x-3.5,y-1.7) sdf.line_to(x,y+1.8) sdf.line_to(x+3.5,y-1.7)
                    sdf.stroke(mix(#xE5E7EC,#x4B525E,self.light),1.35) return sdf.result
                }}
                draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}
            mesh_commit_bar := Row{visible:false width:Fit spacing:6
                mesh_apply := Primary{height:26 text:"Done" padding:Inset{left:10 right:10}}
                mesh_cancel := Command{height:26 text:"Discard"}}
            SolidView{width:1 height:16 margin:Inset{left:2 right:2} draw_bg.color:#(theme_rgb(0x363942, 0xD1D1D6))}}
            command_strip := SolidView{width:Fit height:Fit flow:Right spacing:2 align:Align{y:0.5} draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9))
                component_bar := Row{visible:false width:Fit spacing:2
                vertices := Component{text:"" a11y_name:"Vertex select (1)" draw_icon.svg:crate_resource("self:resources/modeling/component-vertex.svg")}
                edges := Component{text:"" a11y_name:"Edge select (2)" draw_icon.svg:crate_resource("self:resources/modeling/component-edge.svg")}
                faces := Component{text:"" a11y_name:"Face select (3)" draw_icon.svg:crate_resource("self:resources/modeling/component-face.svg")}}
            view_menu := Menu{width:48 labels:["View" "Frame selected    F" "Frame all" "Top view" "Toggle toolbar    T" "Toggle sidebar    N" "Cutaway room from view"]}
            select_menu := Menu{width:56 labels:["Select" "Next object" "Previous object" "Hide selected" "Show all"]}
            add_menu := Menu{width:44 labels:["Add"]}
            object_menu := Menu{width:58 labels:["Object" "Edit mesh    Tab" "Duplicate" "Delete" "Move to collection…    M"]}
            mesh_menu := Menu{width:52 visible:false labels:["Mesh" "Subdivide" "Mirror" "Delete selection"]}
            component_menu := Menu{width:58 visible:false}
            SolidView{width:1 height:16 margin:Inset{left:2 right:2} draw_bg.color:#(theme_rgb(0x363942, 0xD1D1D6))}
            find_tool := Tool{height:26 padding:Inset{left:6 right:7} spacing:4 text:"Find tool  ·  F3"
                a11y_name:"Search modeling tools (F3)" icon_walk:Walk{width:13 height:13}
                draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9)) draw_icon +:{svg:crate_resource("self:resources/modeling/search.svg") color:#(theme_rgb(0xC8CDD6, 0x4B525E))}}
            ai_drawer_btn := Tool{height:26 padding:Inset{left:7 right:7} text:"AI edit"
                a11y_name:"Toggle AI room composition drawer"
                draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9)) draw_text +:{color:#(theme_rgb(0xE5E7EC, 0x232933)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}
            }
            header_fill := View{width:Fill height:1}
            view_group := SolidView{width:Fit height:Fit flow:Right spacing:4 align:Align{y:0.5} draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9))
            viewport_options := Row{width:Fit spacing:4
            local_view := Command{height:24 text:"Local view" a11y_name:"Isolate selection or return to the room view"}
            grid_lock := Glyph{width:26 height:24 a11y_name:"Snap moves to a 10 cm grid" draw_icon.svg:crate_resource("self:resources/modeling/snap.svg")}
            wire_overlay := Glyph{width:26 height:24 a11y_name:"Show wireframe overlay" draw_icon.svg:crate_resource("self:resources/modeling/wire.svg")}
            shading_bar := Row{width:Fit spacing:2
                solid_shading := Glyph{width:26 height:24 a11y_name:"Studio lighting" draw_icon.svg:crate_resource("self:resources/modeling/solid.svg")}
                flat_shading := Glyph{width:26 height:24 a11y_name:"Flat material color" draw_icon.svg:crate_resource("self:resources/modeling/flat.svg")}}}
            SolidView{width:1 height:16 draw_bg.color:#(theme_rgb(0x363942, 0xD1D1D6))}
            undo := Glyph{width:26 height:24 a11y_name:"Undo" draw_icon.svg:crate_resource("self:resources/modeling/undo.svg")}
            redo := Glyph{width:26 height:24 a11y_name:"Redo" draw_icon.svg:crate_resource("self:resources/modeling/redo.svg")}}}
        }
        SolidView{width:Fill height:1 draw_bg.color:#(theme_rgb(0x141519, 0xDCE0E8))}
        tool_search := CommandPalette{max_rows:9
            draw_panel +:{color:#(theme_rgb(0x23252A, 0xFFFFFF)) border_color:#(theme_rgb(0x4A4F5C, 0xC5CBD3))}
            draw_label +:{color:#(theme_rgb(0xE5E7EC, 0x1C1C1E)) color_active:#(theme_rgb(0xFFFFFF, 0x0055B8)) color_match:#(theme_rgb(0x64B5FF, 0x007AFF))}
            draw_row +:{color_active:#(theme_rgb(0x19334D, 0xE5F0FF)) color_hover:#(theme_rgb(0x2D313A, 0xF0F4FA))}
            draw_heading.color:#(theme_rgb(0xA8B2C1, 0x5B6270)) draw_meta.color:#(theme_rgb(0x98A0AD, 0x6E7480))}
        photo_map_bar := Row{visible:false padding:Inset{left:10 right:10 top:5 bottom:5} spacing:8
            Heading{text:"AI"}
            photo_map_message := Caption{}
            photo_map_dismiss := Tool{text:"×" width:28 a11y_name:"Dismiss"}}
        library_bar := Row{padding:Inset{left:8 right:8 top:4 bottom:4} library := Choice{width:185} open_scene := Tool{text:"Open"}
            open_scene_file := Tool{text:"Open file…"} new_scene := Tool{text:"New"} scene_name := Field{empty_text:"Scene name"}
            save_scene_btn := Tool{text:"Save"} save_as := Tool{text:"Save As…"} delete_scene := Tool{text:"Delete"}}

        room_photo_panel := Panel{visible:false width:Fill height:Fill flow:Down spacing:1 draw_bg.color:#(theme_rgb(0x18191D, 0xF2F2F7))
            Strip{height:40 padding:Inset{left:14 right:14} draw_bg.color:#(theme_rgb(0x202227, 0xF6F7F9))
                Heading{text:"Room from photo" draw_text.text_style:mod.widgets.ux.TEXT_TITLE{}}
                photo_filename := Caption{max_lines:1} photo_cancel := Command{height:28 text:"Cancel"}}
            View{width:Fill height:Fill flow:Right spacing:10 padding:10
                photo_source := VideoPlayer{width:Fill height:Fill}
                mod.widgets.ux.Card{width:330 height:Fill flow:Down padding:14 spacing:9 draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}
                    Heading{text:"Rear wall" draw_text.text_style:mod.widgets.ux.TEXT_TITLE{}} photo_instruction := Caption{}
                    photo_back := Command{height:30 text:"Undo last corner"}
                    photo_rectified := VideoPlayer{visible:false width:Fill height:114}
                    SolidView{width:Fill height:1 draw_bg.color:#(theme_rgb(0x363942, 0xE2E5EC))}
                    Heading{text:"Room dimensions" draw_text.text_style:mod.widgets.ux.TEXT_TITLE{}} Caption{text:"Enter the inside measurements in metres."}
                    Row{Txt{width:62 text:"Width"} photo_width := Field{height:30 text:"6"} Txt{text:"m"}}
                    Row{Txt{width:62 text:"Depth"} photo_depth := Field{height:30 text:"4"} Txt{text:"m"}}
                    Row{Txt{width:62 text:"Height"} photo_height := Field{height:30 text:"2.6"} Txt{text:"m"}}
                    View{width:1 height:Fill}
                    photo_error := Caption{draw_text.color:#(theme_rgb(0xFF9F6E, 0xC83E1D))}
                    photo_place := Primary{width:Fill height:36 text:"Place room shell"}}}}
        modeling_body := View{width:Fill height:Fill flow:Right spacing:2
            viewport_column := Panel{width:Fill height:Fill flow:Down spacing:0 draw_bg.color:#(theme_rgb(0x1E2025, 0xE5E7EC))
                viewport_body := Panel{width:Fill height:Fill flow:Overlay draw_bg.color:#27292c
                    canvas := ModelViewport{width:Fill height:Fill}
                    view_readout := View{width:Fill height:Fill flow:Down padding:Inset{left:50 top:8 right:97 bottom:8}
                        viewport_context := Txt{width:Fill max_lines:2 text_overflow:Ellipsis draw_text +:{color:#edf0f3 text_style.font_size:10}}
                        transform_readout := SolidView{visible:false width:Fit height:Fit margin:Inset{top:5}
                            padding:Inset{left:10 right:10 top:5 bottom:5} draw_bg.color:#19334d
                            transform_value := Heading{max_lines:1 draw_text.color:#e9f2ff}}
                    }
                    tool_shelf := Panel{width:42 height:Fit flow:Down padding:Inset{left:3 right:3 top:4 bottom:3} spacing:2
                        draw_bg +:{light:uniform(mod.widgets.ux.LIGHT) pixel:fn(){
                            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                            sdf.box(-2.,-2.,self.rect_size.x+1.5,self.rect_size.y+1.5,4.)
                            sdf.fill_keep(mix(#x202227,#xF6F7F9,self.light)) sdf.stroke(mix(#x3E424B,#xD1D1D6,self.light),1.) return sdf.result
                        }}
                    tool_select := ShelfTool{text:"" a11y_name:"Select" draw_icon.svg:crate_resource("self:resources/modeling/select.svg")}
                    box_select := ShelfTool{visible:false text:"" a11y_name:"Box select mesh components (B)" draw_icon.svg:crate_resource("self:resources/modeling/box-select.svg")}
                    SolidView{width:Fill height:1 margin:Inset{left:6 right:6 top:2 bottom:2} draw_bg.color:#(theme_rgb(0x3E424B, 0xD1D1D6))}
                    tool_move := ShelfTool{text:"" a11y_name:"Move" draw_icon.svg:crate_resource("self:resources/modeling/move.svg")}
                    tool_rotate := ShelfTool{text:"" a11y_name:"Rotate" draw_icon.svg:crate_resource("self:resources/modeling/rotate.svg")}
                    tool_scale := ShelfTool{text:"" a11y_name:"Scale" draw_icon.svg:crate_resource("self:resources/modeling/scale.svg")}
                    mesh_shelf := Group{visible:false spacing:2 padding:Inset{top:3}
                    SolidView{width:Fill height:1 margin:Inset{left:5 right:5 bottom:3} draw_bg.color:#(theme_rgb(0x3E424B, 0xD1D1D6))}
                    tool_extrude := ShelfTool{text:"" a11y_name:"Extrude" draw_icon +:{svg:crate_resource("self:resources/modeling/extrude.svg") color:#(theme_rgb(0xE3CBA6, 0xA86E22))}}
                    tool_inset := ShelfTool{text:"" a11y_name:"Inset" draw_icon +:{svg:crate_resource("self:resources/modeling/inset.svg") color:#(theme_rgb(0xE3CBA6, 0xA86E22))}}
                    tool_bevel := ShelfTool{text:"" a11y_name:"Bevel" draw_icon +:{svg:crate_resource("self:resources/modeling/bevel.svg") color:#(theme_rgb(0xE3CBA6, 0xA86E22))}}
                    sketch := ShelfTool{text:"" a11y_name:"Draw face" draw_icon +:{svg:crate_resource("self:resources/modeling/draw-face.svg") color:#(theme_rgb(0xA7D0BE, 0x267B5A))}}
                    tool_loop := ShelfTool{text:"" a11y_name:"Loop cut" draw_icon +:{svg:crate_resource("self:resources/modeling/loop.svg") color:#(theme_rgb(0xE3CBA6, 0xA86E22))}}
                    }
                    shelf_labels := Tool{width:Fill height:22 padding:0 text:"»" a11y_name:"Toggle wide toolbar" draw_bg.color:#(theme_rgb(0x2B2E35, 0xE9ECF2))}}
                    View{width:Fill height:Fill flow:Down align:Align{x:1} padding:Inset{top:100 right:12} spacing:4
                    nav_zoom := Glyph{a11y_name:"Zoom" draw_icon.svg:crate_resource("self:resources/modeling/zoom.svg")}
                    tool_pan := Glyph{a11y_name:"Pan" draw_icon.svg:crate_resource("self:resources/modeling/pan.svg")}
                    tool_orbit := Glyph{a11y_name:"Orbit" draw_icon.svg:crate_resource("self:resources/modeling/orbit.svg")}
                    tool_frame := Glyph{a11y_name:"Frame selection" draw_icon.svg:crate_resource("self:resources/modeling/frame.svg")}
                    }
                    context_popup := Panel{visible:false width:206 height:Fit flow:Down padding:4 spacing:1
                        draw_bg.color:#(theme_rgb(0x2B2E35, 0xFFFFFF))
                        context_title := Heading{width:Fill height:24 max_lines:1 text_overflow:Ellipsis
                            padding:Inset{left:9 right:5 top:3} draw_text.color:#(theme_rgb(0xB9C5D4, 0x5B6270))}
                        context_a := ContextItem{} context_b := ContextItem{} context_c := ContextItem{}
                        context_d := ContextItem{} context_e := ContextItem{} context_f := ContextItem{}}
                    empty_starter := View{visible:false width:Fill height:Fill align:Align{x:0.5 y:0.5} padding:10
                        show_bg:true
                        draw_bg +:{
                            light:uniform(mod.widgets.ux.LIGHT)
                            pixel:fn(){return mix(#x12141990,#xE8ECF488,self.light)}
                        }
                        starter_card := Panel{
                            width:404 height:Fit flow:Down padding:16 spacing:10
                            draw_bg +:{
                                light:uniform(mod.widgets.ux.LIGHT)
                                pixel:fn(){
                                    let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                                    sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,10.0)
                                    sdf.fill_keep(mix(#x22242A,#xFFFFFF,self.light))
                                    sdf.stroke(mix(#x30343D,#xD9DDE5,self.light),1.0)
                                    return sdf.result
                                }
                            }
                            Heading{text:"How would you like to start this scene?" draw_text.text_style:mod.widgets.ux.FONT_BOLD{font_size:13.5}}
                            starter_hint := Caption{max_lines:2 text:"Open a default scene from the library, build from photos, or describe a workspace in Studio Agent."}
                            starter_agent := Primary{width:Fill height:36 text:"✦ Describe Workspace in Agent"}
                            Row{spacing:8
                                starter_cube := Command{width:Fill height:34 text:"Load Starter Cube"}
                                starter_photo := Command{width:Fill height:34 text:"Build from Photos"}
                            }
                            Row{spacing:8
                                starter_dismiss := Command{width:Fill height:34 text:"Start Blank 3D Grid"}
                                starter_skip := Command{width:Fill height:34 text:"Open Default Scene"}
                            }
                        }
                    }
                }
                asset_drawer := Panel{visible:false width:Fill height:164 flow:Down spacing:3 padding:4
                    Strip{height:32 Icon{width:18 height:18 icon_walk:Walk{width:15 height:15} draw_icon +:{svg:crate_resource("self:resources/modeling/assets.svg") color:#(theme_rgb(0x64B5FF, 0x007AFF))}}
                        Heading{text:"Asset Browser"} asset_filter := Field{width:200 empty_text:"Search assets"}
                        asset_count := Caption{max_lines:1} close_browser := Tool{text:"Close"}}
                    asset_empty := Caption{visible:false text:"No matching assets"}
                    asset_grid := PortalList{width:Fill height:Fill
                        AssetRow := Row{height:108 spacing:5
                            a := AssetSlot{} b := AssetSlot{} c := AssetSlot{} d := AssetSlot{}}}
                }
                viewpoint := Caption{visible:false}
                agent_bar := Row{visible:false padding:Inset{left:6 right:6 top:4 bottom:4} proposal_provider := Choice{width:162 labels:["Studio Agent"]} instruction := Field{empty_text:"Describe a scene edit"} propose := Tool{text:"Preview"}}
                reference_row := Row{padding:Inset{left:6 right:6} reference_prompt := Caption{} reference_choices := Choice{width:156} confirm_reference := Tool{text:"Use selection"}}
                source_label := Caption{padding:Inset{left:6 right:6}}
                proposal_row := Row{padding:Inset{left:6 right:6 bottom:4} summary := Caption{} apply := Primary{text:"Apply proposal"} cancel := Tool{text:"Discard proposal"}}

            }
            side_grip := SolidView{width:4 height:Fill draw_bg.color:#(theme_rgb(0x141519, 0xDCE0E8))}
            side := Panel{width:360 height:Fill flow:Down spacing:1
                Strip{Heading{text:"Outliner"} tree_filter := Field{empty_text:"Search objects"}
                    outliner_options := Glyph{width:26 height:24 a11y_name:"Filter Outliner and set restriction columns" draw_icon.svg:crate_resource("self:resources/modeling/filter.svg")}
                    move_collection := Glyph{width:26 height:24 a11y_name:"Move selected object to collection" draw_icon.svg:crate_resource("self:resources/modeling/move-collection.svg")}}
                collection_bar := Panel{visible:false width:Fill height:Fit flow:Down padding:8 spacing:5 draw_bg.color:#(theme_rgb(0x2A2D34, 0xF2F4F8))
                    collection_target := Heading{width:Fill max_lines:1}
                    collection_choices := Choice{width:Fill}
                    collection_name := Field{empty_text:"New collection name"}
                    Row{View{width:Fill height:1} collection_cancel := Command{text:"Cancel"} collection_apply := Primary{text:"Move"}}}
                tree_options_panel := Panel{visible:false width:Fill height:Fit flow:Down padding:8 spacing:5 draw_bg.color:#(theme_rgb(0x2A2D34, 0xF2F4F8))
                    Row{spacing:6 Txt{width:52 text:"Display"} tree_visibility := Choice{width:Fill labels:["All objects" "Visible only" "Hidden only"]}}
                    Row{pick_column := Command{width:Fit text:"Picking column"}
                        View{width:Fill height:1}
                        reveal_objects := Command{height:26 padding:Inset{left:6 right:7} spacing:4 a11y_name:"Reveal all hidden scene objects"
                            draw_text +:{color:#(theme_rgb(0xE2E6EB, 0x232933)) text_style.font_size:9.5} icon_walk:Walk{width:16 height:16}
                            draw_icon +:{svg:crate_resource("self:resources/modeling/hidden.svg") color:#(theme_rgb(0xCBD2DC, 0x4B525E))}}}}
                Strip{height:26 spacing:4 padding:Inset{left:2 right:15} draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8))
                    tree_fold := SectionTitle{height:24 text:"Scene Collection" a11y_name:"Toggle scene collection"
                        padding:Inset{left:22 right:2} spacing:5 draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8))
                        icon_walk:Walk{width:14 height:14} draw_icon +:{svg:crate_resource("self:resources/modeling/collection.svg") color:#(theme_rgb(0xE2CEA6, 0x9E7E46))}
                        draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}
                    tree_count := Heading{max_lines:1 draw_text.color:#(theme_rgb(0xB8BEC9, 0x5B6270))}}
                outliner := PortalList{width:Fill height:235
                    scroll_bar +:{bar_size:9.0 bar_side_margin:2.0 draw_bg +:{size:4.0 color:#(theme_rgb(0x5A606B, 0xB8BFC9)) color_hover:#(theme_rgb(0x8890A0, 0x8F98A6)) color_drag:#(theme_rgb(0xA8B0C0, 0x6F7887))}}
                    Assembly := SolidView{width:Fill height:24 flow:Right padding:Inset{left:4 right:13} spacing:2 align:Align{y:0.5} draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8))
                        group_toggle := Disclosure{a11y_name:"Expand collection" draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8)) draw_icon.svg:crate_resource("self:resources/modeling/disclosure-closed.svg")}
                        group_collapse := Disclosure{visible:false a11y_name:"Collapse collection" draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8)) draw_icon.svg:crate_resource("self:resources/modeling/disclosure-open.svg")}
                        Icon{width:15 height:15 icon_walk:Walk{width:13 height:13} draw_icon +:{svg:crate_resource("self:resources/modeling/collection.svg") color:#(theme_rgb(0xD9C38E, 0x9E7E46))}}
                        collection := Entry{draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8)) draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10}}}
                        group_eye := Eye{a11y_name:"Hide collection" draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8)) draw_icon.svg:crate_resource("self:resources/modeling/eye.svg")}
                        group_hidden := Eye{visible:false a11y_name:"Show collection" draw_bg.color:#(theme_rgb(0x202227, 0xF2F4F8)) draw_icon.svg:crate_resource("self:resources/modeling/hidden.svg")}}
                    DataRow := Row{height:24 padding:Inset{left:27 right:5} spacing:3
                        SolidView{width:1 height:Fill draw_bg.color:#(theme_rgb(0x454954, 0xC5CBD3))} SolidView{width:6 height:1 draw_bg.color:#(theme_rgb(0x454954, 0xC5CBD3))}
                        Icon{width:16 height:16 icon_walk:Walk{width:14 height:14} draw_icon +:{svg:crate_resource("self:resources/modeling/mesh.svg") color:#(theme_rgb(0x74C98A, 0x248A3D))}}
                        data_name := Entry{draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF)) draw_text.color:#(theme_rgb(0xA4D4AE, 0x1D7A34))}}
                    Normal := TreeRow{} Grouped := TreeRow{indent := TreeGuide{}}
                    Muted := MutedRow{} GroupedMuted := MutedRow{indent := TreeGuide{}}
                    Selected := ActiveRow{} GroupedSelected := ActiveRow{indent := TreeGuide{}}}
                tree_grip := SolidView{height:4 width:Fill draw_bg.color:#(theme_rgb(0x141519, 0xDCE0E8))}
                Strip{height:30 spacing:5 padding:Inset{left:8 right:6} Icon{width:15 height:15 icon_walk:Walk{width:13 height:13} draw_icon +:{svg:crate_resource("self:resources/modeling/object.svg") color:#(theme_rgb(0x64B5FF, 0x007AFF))}}
                    properties_title := Heading{width:Fill max_lines:1 text_overflow:Ellipsis text:"Properties"}
                    object_actions := Row{width:Fit height:Fit spacing:2
                        focus_object := Command{height:24 padding:Inset{left:6 right:6 top:2 bottom:2} text:"Frame" a11y_name:"Frame selected object"}
                        hide_object := Command{height:24 padding:Inset{left:6 right:6 top:2 bottom:2} text:"Hide" a11y_name:"Toggle visibility of selected object"}
                        duplicate := Glyph{width:24 height:24 a11y_name:"Duplicate object" draw_icon.svg:crate_resource("self:resources/modeling/duplicate.svg")}
                        remove := Glyph{width:24 height:24 a11y_name:"Delete object" draw_icon.svg:crate_resource("self:resources/modeling/delete.svg")}}}
                top_height := Txt{visible:false width:Fill max_lines:1 margin:Inset{left:8 right:6}}
                View{width:Fill height:Fill flow:Right spacing:1
                    Panel{width:52 height:Fill flow:Down spacing:3 padding:Inset{top:4} align:Align{x:0.5} draw_bg.color:#(theme_rgb(0x1E2025, 0xEEF1F6))
                        props_object := ContextTab{text:"Object" a11y_name:"Object properties" draw_icon +:{svg:crate_resource("self:resources/modeling/object.svg") color:#(theme_rgb(0xE6A568, 0xC47626))}}
                        props_asset := ContextTab{text:"Assets" a11y_name:"Asset library" draw_icon +:{svg:crate_resource("self:resources/modeling/assets.svg") color:#(theme_rgb(0x64B5FF, 0x007AFF))}}
                        props_room := ContextTab{text:"Room" a11y_name:"Scene properties" draw_icon +:{svg:crate_resource("self:resources/modeling/room.svg") color:#(theme_rgb(0x74C98A, 0x248A3D))}}
                        mesh_tool_tab := ContextTab{visible:false text:"Tool" a11y_name:"Active tool settings" draw_icon +:{svg:crate_resource("self:resources/modeling/active-tool.svg") color:#(theme_rgb(0x64B5FF, 0x007AFF))}}
                        mesh_model_tab := ContextTab{visible:false text:"Mesh" a11y_name:"Mesh data and selection centre" draw_icon +:{svg:crate_resource("self:resources/modeling/mesh.svg") color:#(theme_rgb(0x74C98A, 0x248A3D))}}
                        mesh_color_tab := ContextTab{visible:false text:"Color" a11y_name:"Face materials" draw_icon +:{svg:crate_resource("self:resources/modeling/color.svg") color:#(theme_rgb(0xE88A8E, 0xC93B44))}}}
                inspector := ScrollYView{width:Fill height:Fill flow:Down spacing:6 padding:6
                    transform_panel := Group{
                        Row{spacing:6
                            Icon{width:16 height:16 icon_walk:Walk{width:15 height:15} draw_icon +:{svg:crate_resource("self:resources/modeling/object.svg") color:#(theme_rgb(0xE6A568, 0xC47626))}}
                            selected_name := Field{empty_text:"Instance name"}}
                        InspectorSection{
                            pose_fold := SectionTitle{text:"Transform"}
                            pose_fields := SectionBody{
                            VectorRow{caption +:{text:"Location"} position_axes := AxisTriplet{
                                x := MetricAxis{label:"X" draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                                y := MetricAxis{label:"Y" draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                                z := MetricAxis{label:"Z" draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                            } VectorUnit{text:"m"}}
                            VectorRow{caption +:{text:"Rotation"} rotation_axes := AxisTriplet{
                                tilt_x := MetricAxis{label:"X" step:1 snap:5 precision:2 draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                                tilt_y := MetricAxis{label:"Y" step:1 snap:5 precision:2 draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                                yaw := MetricAxis{label:"Z" step:1 snap:5 precision:2 draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                            } VectorUnit{width:14 text:"°"}}
                            VectorRow{caption +:{text:"Scale"} scale_axes := AxisTriplet{
                                scale_x := MetricAxis{label:"X" step:0.01 snap:0.1 precision:3 draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                                scale_y := MetricAxis{label:"Y" step:0.01 snap:0.1 precision:3 draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                                scale_z := MetricAxis{label:"Z" step:0.01 snap:0.1 precision:3 draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                            } VectorUnit{width:14 text:"×"}}
                            update := Command{height:24 text:"Apply pose"}
                        }}
                        InspectorSection{size_fold := SectionTitle{text:"Geometry"}
                            size_fields := SectionBody{
                            VectorRow{caption +:{text:"Size"} dimensions_axes := AxisTriplet{
                                size_x := MetricAxis{label:"X" draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                                size_y := MetricAxis{label:"Y" draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                                size_z := MetricAxis{label:"Z" draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                            } VectorUnit{text:"m"}}
                            apply_size := Command{height:24 text:"Resize mesh"}
                            View{width:Fill height:28 flow:Overlay
                                mesh_edit := Tool{width:Fill height:Fill text:"Edit mesh" a11y_name:"Edit the selected instance geometry"
                                    align:Align{x:0 y:0.5} spacing:6 padding:Inset{left:8 right:4}
                                    icon_walk:Walk{width:14 height:14}
                                    draw_icon +:{svg:crate_resource("self:resources/modeling/mesh.svg") color:#(theme_rgb(0x74C98A, 0x248A3D))}
                                    draw_bg.color:#(theme_rgb(0x2B2E35, 0xEEF1F6)) draw_text.text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}
                                View{width:Fill height:Fill clip_x:true padding:Inset{left:96 right:8} align:Align{x:1 y:0.5}
                                    pin := Txt{width:Fill max_lines:1 text_overflow:Ellipsis align:Align{x:1 y:0.5} draw_text.color:#(theme_rgb(0xB8BEC9, 0x5B6270)) draw_text.text_style.font_size:9.5}}
                            }
                        }}
                InspectorSection{placement_fold := SectionTitle{draw_bg.expanded:0. text:"Placement"}
                    placement_fields := SectionBody{visible:false
                Row{support := Choice{width:Fill} snap := Tool{text:"Snap"}}
                Row{validation := Caption{} next_issue := Tool{text:"Inspect issue"}}
                    }}
                    }
                    assets_panel := Group{visible:false
                        InspectorSection{
                            Strip{height:28 padding:Inset{left:7 right:5}
                                Heading{width:Fill text:"Model templates"}
                                template_reset := Tool{text:"Restore defaults"}}
                            SectionBody{spacing:5
                                template_kind := Choice{width:Fill labels:["Four-legged table" "Box" "Bottle cap" "Open-front room"]}
                                Caption{text:"Defaults are ready to use. Edit any value to suit your scene."}
                                Row{template_label_x := Txt{text:"Length (mm)"} template_x := Field{}}
                                template_y_row := Row{template_label_y := Txt{text:"Width (mm)"} template_y := Field{}}
                                Row{template_label_z := Txt{text:"Table height (mm)"} template_z := Field{}}
                                template_table_rows := Group{
                                    Row{Txt{text:"Top thickness (mm)"} template_slab := Field{empty_text:"Automatic"}}
                                    Row{Txt{text:"Leg width (mm)"} template_leg := Field{empty_text:"Automatic"}}
                                }
                                template_mass_row := Row{visible:false
                                    template_label_mass := Txt{text:"Mass (g)"} template_mass := Field{}}
                                Row{
                                    template_preview := Tool{text:"Preview model"}
                                    template_place := Primary{width:Fill text:"Place in scene"}
                                }
                                template_tile := Panel{visible:false width:Fill height:104 flow:Overlay draw_bg.color:#27292d
                                    template_view := ModelViewport{width:Fill height:Fill thumbnail:true}}
                                template_status := Caption{}
                            }
                        }
                        mesh_creation := Group{spacing:5
                            Row{mesh_create := Primary{text:"Add mesh"} mesh_import := Tool{text:"Import…"}}
                            primitive := Choice{width:Fill labels:["Cube" "Plane" "Cylinder" "UV sphere"]}
                        }
                        InspectorSection{
                            Strip{height:32 padding:Inset{left:7 right:5} spacing:5
                                palette := Choice{width:Fill height:26}
                                reload := Tool{text:"Refresh" height:26 draw_bg.color:#(theme_rgb(0x2B2E35, 0xFFFFFF))}}
                            palette_tile := Panel{width:Fill height:114 flow:Overlay draw_bg.color:#27292d
                                asset_detail_preview := ModelViewport{width:Fill height:Fill thumbnail:true}}
                            SectionBody{spacing:6
                                selected_asset_info := Caption{}
                                Row{spacing:5
                                    place_cursor := Primary{text:"Place in scene" width:Fill height:28}
                                    edit_library_asset := Command{text:"Edit asset" width:Fit height:28}}
                                add := Tool{text:"Place at centre" height:26 align:Align{x:0. y:0.5}
                                    padding:Inset{left:6 right:6} draw_bg.color:#(theme_rgb(0x23252A, 0xFFFFFF)) draw_text.color:#(theme_rgb(0xC2CAD4, 0x4B525E))}
                            }
                        }
                    }
                    room_panel := Group{visible:false
                Row{top_view := Tool{text:"Top view"} fit_view := Tool{text:"Frame all"}}
                Row{Txt{text:"Cut height (m)"} section_height := Field{text:"1.5"} section_view := Tool{text:"Section"}}
                cutaway := Tool{text:"Cutaway from view"}
                Caption{text:"Room size in metres"}
                Row{Txt{text:"W"} room_w := Field{} Txt{text:"D"} room_d := Field{} apply_room := Tool{text:"Set"}}
                registration_mode := Tool{text:"Room registration"}
                registration_panel := View{visible:false width:Fill height:Fit flow:Down spacing:6
                    Caption{text:"Drag teal robot pad or camera markers in 3D · Shift+drag turns heading or camera Z"}
                    Caption{text:"Teal outline: robot origin · arrow: +X forward · green: +Y left"}
                    Caption{text:"Robot start · X Y (m), heading (°)"}
                    robot_start := Field{height:36 empty_text:"0 0 0"}
                    Caption{text:"Fixed cameras · one per line: name X Y Z (m) roll pitch yaw (°)"}
                    camera_poses := Field{width:Fill height:76 is_multiline:true empty_text:"e.g. ceiling 0 1 2.4 0 90 0"}
                    apply_registration := Primary{height:36 text:"Apply registration"}
                }

                        discard := Tool{text:"Reopen saved layout"}
                Caption{text:"Randomized start area"}
                area_support := Choice{width:Fill}
                Caption{text:"Bounds from support centre in metres. Leave blank for the whole surface."}
                Row{area_x_min := Field{empty_text:"Min X"} area_x_max := Field{empty_text:"Max X"}}
                Row{area_y_min := Field{empty_text:"Min Y"} area_y_max := Field{empty_text:"Max Y"}}
                Row{area_save := Tool{text:"Set start area"} area_clear := Tool{text:"Remove area"}}
                area_status := Caption{}
                Caption{text:"Experiment ranges"}
                rule_list := Choice{width:Fill}
                Row{Txt{text:"Name"} rule_name := Field{empty_text:"Range name"}}
                Row{Txt{text:"Property"} rule_property := Choice{width:Fill}}
                rule_target_row := Row{Txt{text:"Object"} rule_target := Choice{width:Fill}}
                Row{Txt{text:"Min"} rule_min := Field{} Txt{text:"Max"} rule_max := Field{}}
                Row{rule_apply := Tool{text:"Save range"} rule_delete := Tool{text:"Remove range"}}

                    }
                }
                mesh_panel := ScrollYView{visible:false width:Fill height:Fill flow:Down spacing:6 padding:6
                Group{spacing:1 padding:Inset{left:3 right:3 top:1 bottom:3}
                mesh_identity := Row{height:22
                    Icon{width:16 height:16 icon_walk:Walk{width:14 height:14} draw_icon +:{svg:crate_resource("self:resources/modeling/mesh.svg") color:#(theme_rgb(0x74C98A, 0x248A3D))}}
                    mesh_identity_name := Heading{width:Fill max_lines:1 text_overflow:Ellipsis}}
                mesh_target := Caption{max_lines:1 text_overflow:Ellipsis margin:Inset{left:21} draw_text.color:#(theme_rgb(0xA8B0BC, 0x5B6270)) draw_text.text_style.font_size:9.5}}
                mesh_parts_row := Row{Txt{text:"Part"} mesh_parts := Choice{width:Fill} place_parts := Command{visible:false text:"Place all parts"}}
                mesh_data_section := InspectorSection{visible:false
                    Strip{height:26 Heading{text:"Geometry"}}
                    SectionBody{spacing:6
                        Row{Txt{width:54 text:"Name"} mesh_name := Field{empty_text:"Asset name"}}
                        Row{Txt{width:54 text:"Size"} mesh_extent := Caption{max_lines:2}}
                    }}
                mesh_op_section := InspectorSection{
                Strip{height:30 padding:0 spacing:0 draw_bg.color:#(theme_rgb(0x2A2D34, 0xEEF1F6))
                    material_heading := Heading{visible:false width:Fill max_lines:1 text:"Material"}
                    operation_picker := Row{width:Fill
                    mesh_tools := Choice{width:Fill height:30 padding:Inset{left:9 right:21}
                        icons:[crate_resource("self:resources/modeling/move.svg") crate_resource("self:resources/modeling/rotate.svg")
                              crate_resource("self:resources/modeling/scale.svg") crate_resource("self:resources/modeling/extrude.svg")
                              crate_resource("self:resources/modeling/inset.svg")]
                        icon_walk:Walk{width:15 height:15 margin:Inset{right:6}} draw_icon.color:#(theme_rgb(0xE5EDF7, 0x232933))
                        draw_bg +:{pixel:fn(){
                            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                            let x=self.rect_size.x-13.0 let y=self.rect_size.y*0.5
                            sdf.move_to(x-4.,y-2.) sdf.line_to(x,y+2.) sdf.line_to(x+4.,y-2.)
                            let arr_c=mix(#xDCE4F0,#x4B525E,self.light)
                            let arrow=sdf.stroke(arr_c,1.3).a
                            let face=mix(mix(#x2A2D34,#xEEF1F6,self.light),mix(#x353944,#xE2E7F0,self.light),self.hover)
                            return mix(mix(face,mix(#x18191D,#xD8DCE4,self.light),step(self.rect_size.y-1.,self.pos.y*self.rect_size.y)),arr_c,arrow)
                        }}
                        draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10.5}}}}}
                SectionBody{spacing:7 padding:Inset{left:8 right:8 top:8 bottom:8}
                mesh_axis_row := Row{spacing:4 Txt{width:66 max_lines:1 text:"Axis"} mesh_axis := PropSegmented{width:Fill height:26 min_height:0 segment_height:26 segment_padding:2 options:["X" "Y" "Z" "Normal"] selected:2
                    draw_bg.color:#(theme_rgb(0x1A1C21, 0xE5E8EF)) draw_pill +:{color:#(theme_rgb(0x0A84FF, 0x007AFF)) color_hover:#(theme_rgb(0x343842, 0xD8DEE8))}
                    draw_text +:{color:#(theme_rgb(0xC8CDD6, 0x3A414D)) text_style.font_size:10} draw_text_selected +:{color:#xFFFFFF text_style.font_size:10}}}
                mesh_value_row := Row{height:28 spacing:4
                    mesh_grip := Command{width:70 height:26 text:"Distance" a11y_name:"Drag to adjust the tool amount or click to type"
                        align:Align{x:0. y:0.5} padding:Inset{left:12 right:0} draw_text +:{color:#(theme_rgb(0xE1E6ED, 0x232933)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:10}}
                        draw_bg +:{pixel:fn(){
                            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                            let y=self.rect_size.y*0.5
                            sdf.move_to(3.,y-4.) sdf.line_to(3.,y+4.)
                            sdf.move_to(6.,y-4.) sdf.line_to(6.,y+4.)
                            return mix(mix(mix(#x23252A,#xF2F4F8,self.light),mix(#x19334D,#xE5F0FF,self.light),self.hover),mix(#x9FAAB8,#x5B6270,self.light),sdf.stroke(#fff,1.).a)
                        }}}
                    Panel{width:Fill height:26 flow:Right padding:Inset{left:1 right:7} align:Align{y:0.5} draw_bg.color:#(theme_rgb(0x1A1C21, 0xFFFFFF))
                        mesh_value := Field{height:26 text:"0.1" draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:11}}}
                        mesh_unit := Heading{width:Fit margin:Inset{left:5} max_lines:1 text:"m" draw_text.color:#(theme_rgb(0xB8BEC9, 0x5B6270))}}}
                mesh_color_row := Row{visible:false Txt{width:68 text:"Face color"} mesh_color := Field{text:"#6297AC" empty_text:"#RRGGBB"}}
                color_palette := Row{visible:false
                    material_gray := Tool{width:Fill text:"Clay" draw_bg.color:#50575d draw_text.color:#xFFFFFF}
                    material_blue := Tool{width:Fill text:"Blue" draw_bg.color:#395779 draw_text.color:#xFFFFFF}
                    material_gold := Tool{width:Fill text:"Gold" draw_bg.color:#806234 draw_text.color:#xFFFFFF}}
                finish_panel := Group{visible:false spacing:5
                    finish_title := Heading{text:"Surface finish"}
                    finish_roughness := Measure{label:"Roughness" suffix:"" min:0 max:1 precision:2}
                    finish_metallic := Measure{label:"Metallic" suffix:"" min:0 max:1 precision:2}
                    apply_finish := Command{width:Fill text:"Apply finish to selection"}}


                sketch_row := Row{visible:false Txt{text:"Plane Z"} sketch_z := Field{text:"0"} sketch_end := Tool{text:"Finish face"}}
                mesh_help := Caption{draw_text.color:#(theme_rgb(0xB8BEC9, 0x5B6270)) draw_text.text_style.font_size:9.5}
                mesh_action_bar := Row{height:28 spacing:5
                    mesh_preview := Command{width:30 height:28 padding:0 text:"" spacing:4 icon_walk:Walk{width:14 height:14} a11y_name:"Preview operation" draw_icon.svg:crate_resource("self:resources/modeling/eye.svg")}
                    mesh_run := Primary{width:Fill height:28 text:"Apply tool"}}
                }}
                InspectorSection{
                    selection_fold := SectionTitle{text:"Selection"}
                    selection_details := SectionBody{spacing:5 padding:Inset{left:9 right:9 top:7 bottom:7}
                        mesh_selection := Heading{width:Fill max_lines:1 draw_text +:{color:#(theme_rgb(0xF5F5F7, 0x1C1C1E)) text_style.font_size:10.5}}
                        mesh_stats := Caption{max_lines:1 draw_text.color:#(theme_rgb(0xB8BEC9, 0x5B6270))}
                        component_measure := Row{visible:false height:24 spacing:6
                            measure_title := Txt{width:Fill max_lines:1 text_overflow:Ellipsis draw_text.color:#(theme_rgb(0xC1C8D1, 0x4B525E)) draw_text.text_style.font_size:10}
                            measure_value := Heading{max_lines:1 draw_text.text_style.font_size:10.5}}}
                }
                mesh_centre_section := InspectorSection{center_fold := SectionTitle{text:"Median"}
                    center_fields := SectionBody{visible:false
                        VectorRow{caption +:{text:"Local"} centre_axes := AxisTriplet{
                            center_x := MetricAxis{label:"X" draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                            center_y := MetricAxis{label:"Y" draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                            center_z := MetricAxis{label:"Z" draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                        } VectorUnit{text:"m"}}
                        world_row := VectorRow{caption +:{text:"Global"} centre_world_axes := AxisTriplet{
                            world_x := MetricAxis{label:"X" draw_label.color:#(theme_rgb(0xF29494, 0xCC3333))}
                            world_y := MetricAxis{label:"Y" draw_label.color:#(theme_rgb(0x98D98E, 0x248A3D))}
                            world_z := MetricAxis{label:"Z" draw_label.color:#(theme_rgb(0x7BB5FF, 0x0066CC))}
                        } VectorUnit{text:"m"}}
                    }
                }}
                }
            }
        }
        mod.widgets.ux.StatusStrip{
            draw_bg +: {light: mod.widgets.ux.LIGHT}
            status_text := Row{width:Fill
            shortcuts := Row{width:Fill spacing:4
                KeyCap{KeyName{text:"LMB"}} pointer_hint := Hint{text:"Select / drag"}
                KeyCap{KeyName{text:"RMB"}} Hint{text:"Menu"}
                KeyCap{KeyName{text:"MMB"}} Hint{text:"Orbit"}
                KeyCap{KeyName{text:"Tab"}} mode_hint := Hint{text:"Edit mode"}
                component_hint := Row{width:Fit visible:false KeyCap{KeyName{text:"1 / 2 / 3"}} Hint{text:"Components"}}}
            feedback := Caption{visible:false max_lines:1 text_overflow:Ellipsis draw_text.text_style.font_size:9.5}}
            tool_hint := Hint{visible:false width:Fill max_lines:1 text_overflow:Ellipsis}
            header := mod.widgets.ux.StatusHint{}
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct SceneEditorPane {
    #[deref]
    view: View,
    #[rust]
    editor: SceneEditor,
    #[rust]
    loaded: bool,
    #[rust]
    workspace: workspace::Workspace,
    #[rust]
    context_menu: Option<context_menu::ViewportMenu>,
    #[rust]
    baseline: Scene,
    #[rust]
    catalog: Vec<Asset>,
    #[rust]
    pinned: HashMap<Revision, Asset>,
    #[rust]
    saved: Vec<Scene>,
    #[rust]
    selected: Option<String>,
    #[rust]
    rule_selected: Option<String>,
    #[rust]
    top: bool,
    #[rust]
    registration_open: bool,

    #[rust]
    model: Option<modeling::Draft>,
    #[rust]
    room_photo: Option<photo::PhotoDraft>,
    #[rust]
    tabletop_job: Option<tabletop::Job>,
    #[rust]
    photo_map_job: Option<tabletop::MapJob>,
    #[rust]
    scene_camera: Option<Camera>,
    #[rust]
    nav_drag: Option<([f64; 2], bool)>,
    #[rust]
    grid: bool,
    #[rust]
    expanded: bool,
    #[rust]
    library_open: bool,
    #[rust]
    scene_file_path: Option<std::path::PathBuf>,
    #[rust]
    agent_open: bool,
    #[rust]
    starter_dismissed: bool,
    #[rust]
    open_requested: bool,
    #[rust]
    section: Option<f64>,
    #[rust]
    hidden: std::collections::HashSet<String>,
    #[rust]
    cutaway_hidden: std::collections::HashSet<String>,
    #[rust]
    numeric_transform: Option<modeling::NumericTransform>,
    #[rust]
    candidate: Option<Scene>,
    #[rust]
    review: agents::Review,
    #[rust]
    drag: Option<Drag>,
    #[rust]
    reg_drag: Option<RegDrag>,
    /// The viewport pixel under the pointer, so shortcuts follow it as in Blender.
    #[rust]
    pointer: Option<[f64; 2]>,
    #[rust]
    asset_placement: Option<AssetPlacement>,
    #[rust]
    applied_lang_rev: u64,
    /// The issue "Inspect issue" showed last, with its place in the issue list.
    #[rust]
    inspected_issue: Option<(usize, dorobot_studio_core::survey::scene::validation::Issue)>,
    /// The status bar shows a refusal (see `reject`).
    #[rust]
    feedback_rejected: std::cell::Cell<bool>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum RegTarget {
    RobotStart,
    RobotHeading,
    FixedCamera(String),
}

struct RegDrag {
    before: Scene,
    target: RegTarget,
    start: [f64; 2],
    orig_robot: [f64; 3],
    orig_cam: Option<[f64; 6]>,
    moved: bool,
}

enum AssetPlacement {
    Drag(WidgetRef),
    Cursor,
}

struct Drag {
    before: Scene,
    id: String,
    origin: [f64; 3],
    start: [f64; 2],
    moved: bool,
    stretch: [f64; 3],
    angle_deg: f64,
    tool: ActiveTool,
    handle: gpu::GizmoPart,
    /// Started by G, R or S: follows the pointer until a click or Enter confirms it.
    modal: bool,
}
fn project() -> Survey {
    Survey::new(runtime::user_data().join("aisle").join("survey"))
}

impl SceneEditorPane {
    pub(super) fn sanitize_filename(raw: &str, fallback: &str) -> String {
        let cleaned: String = raw
            .trim()
            .chars()
            .map(|c| match c {
                '/' | '\\' | ':' | '*' | '?' | '"' | '<' | '>' | '|' => '-',
                c if c.is_control() => ' ',
                c => c,
            })
            .collect();
        let trimmed = cleaned.trim().trim_matches('.');
        if trimmed.is_empty() {
            fallback.to_owned()
        } else {
            trimmed.to_owned()
        }
    }

    pub(super) fn open_save_scene_dialog(&mut self, cx: &mut Cx) {
        let typed = self.text(cx, ids!(scene_name));
        let base_name = if !typed.trim().is_empty() {
            typed
        } else {
            self.editor.scene.name.clone()
        };
        let stem = Self::sanitize_filename(&base_name, "Untitled room");
        let filename = if stem.ends_with(".scene.json") || stem.ends_with(".json") {
            stem
        } else {
            format!("{stem}.scene.json")
        };
        cx.open_save_file_dialog(
            dorobot_studio_plugin::makepad_platform::file_dialogs::FileDialog::new()
                .set_id(modeling::SCENE_SAVE_AS)
                .set_title("Save scene as".into())
                .set_filename(filename)
                .add_filter("AISLE Scene".into(), vec!["json".into()]),
        );
    }

    pub(super) fn open_scene_file_dialog(&mut self, cx: &mut Cx) {
        cx.open_select_file_dialog(
            dorobot_studio_plugin::makepad_platform::file_dialogs::FileDialog::new()
                .set_id(modeling::SCENE_OPEN_FILE)
                .set_title("Open scene file".into())
                .add_filter("AISLE Scene".into(), vec!["json".into()]),
        );
    }

    pub(super) fn save_scene_to_file(
        &mut self,
        cx: &mut Cx,
        path: &std::path::Path,
    ) -> Result<(), String> {
        let store = project();
        let mut scene = self.editor.scene.clone();
        let derived = dorobot_studio_core::survey::scene::scene_name_from_path(path);
        scene.name = derived.clone();

        // Save into the Survey library as well so Scenes, Tasks, and Run always see it.
        let same_doc = !scene.id.is_empty()
            && self
                .saved
                .iter()
                .any(|s| s.id == scene.id && s.name.eq_ignore_ascii_case(&scene.name));
        let save_as = !same_doc && scene.revision > 0;
        let existing_id = if save_as { "" } else { scene.id.as_str() };
        let existing = store.scenes().unwrap_or_default();
        let name_taken = existing
            .iter()
            .any(|s| s.id != existing_id && s.name.eq_ignore_ascii_case(&scene.name));
        if name_taken {
            scene.name = store.unique_scene_name(&scene.name);
        }
        let snapshot = store
            .save_scene(&scene, save_as)
            .map_err(|e| e.to_string())?;
        store
            .export_scene_file(&snapshot, path)
            .map_err(|e| e.to_string())?;
        self.scene_file_path = Some(path.to_path_buf());
        self.editor.change(scene);
        self.editor.scene = snapshot.clone();
        self.baseline = snapshot.clone();
        self.refresh(cx)?;
        self.sync(cx);
        let msg = if i18n::language() == i18n::Language::Chinese {
            format!("已保存场景「{}」至 {}", snapshot.name, path.display())
        } else {
            format!("Saved scene '{}' to {}", snapshot.name, path.display())
        };
        self.note(cx, &msg);
        Ok(())
    }

    pub(super) fn open_scene_from_file(
        &mut self,
        cx: &mut Cx,
        path: &std::path::Path,
    ) -> Result<(), String> {
        let store = project();
        let imported = store
            .import_scene_file(path)
            .map_err(|e| e.to_string())?;
        self.refresh(cx)?;
        self.open(cx, imported.clone());
        self.scene_file_path = Some(path.to_path_buf());
        let msg = if i18n::language() == i18n::Language::Chinese {
            format!("已打开场景「{}」（{}）", imported.name, path.display())
        } else {
            format!("Opened scene '{}' from {}", imported.name, path.display())
        };
        self.note(cx, &msg);
        Ok(())
    }

    fn save_scene_or_dialog(&mut self, cx: &mut Cx, save_as: bool) -> Result<(), String> {
        let interactive = std::env::var_os("DOROBOT_UX_REPORT").is_none();
        if save_as {
            if interactive {
                self.open_save_scene_dialog(cx);
                return Ok(());
            }
            return self.save_scene(cx, true);
        }
        let typed = self.text(cx, ids!(scene_name));
        let current_name = if typed.trim().is_empty() {
            self.editor.scene.name.trim().to_owned()
        } else {
            typed.trim().to_owned()
        };
        let is_untitled_new = self.editor.scene.revision == 0
            && self.scene_file_path.is_none()
            && (current_name.is_empty()
                || current_name.starts_with("Untitled room")
                || current_name.starts_with("Workspace room"));
        if interactive && is_untitled_new {
            self.open_save_scene_dialog(cx);
            return Ok(());
        }
        self.save_scene(cx, false)
    }

    fn save_scene(&mut self, cx: &mut Cx, save_as: bool) -> Result<(), String> {
        let store = project();
        let mut scene = self.editor.scene.clone();
        let typed = self.text(cx, ids!(scene_name));
        let desired = if typed.is_empty() {
            scene.name.trim().to_owned()
        } else {
            typed
        };
        let mut auto_numbered = false;
        scene.name = if save_as {
            let unique = store.unique_scene_name(&desired);
            if unique != desired {
                auto_numbered = true;
            }
            unique
        } else {
            desired
        };
        let snapshot = match store.save_scene(&scene, save_as) {
            Ok(s) => s,
            Err(e) => {
                let raw = e.to_string();
                if raw.contains("already exists") {
                    self.library_open = true;
                    self.sync(cx);
                    let msg = if i18n::language() == i18n::Language::Chinese {
                        format!(
                            "已存在同名场景「{}」，禁止重名。请修改名称后再保存，或点「另存为」自动编号。",
                            scene.name
                        )
                    } else {
                        format!(
                            "A scene named '{}' already exists. Rename it before saving, or click Save As for an auto-numbered copy.",
                            scene.name
                        )
                    };
                    return Err(msg);
                }
                return Err(raw);
            }
        };
        if save_as {
            self.scene_file_path = None;
        } else if let Some(path) = self.scene_file_path.clone() {
            let _ = store.export_scene_file(&snapshot, &path);
        }
        self.editor.change(scene);
        self.editor.scene = snapshot.clone();
        self.baseline = snapshot.clone();
        self.refresh(cx)?;
        self.sync(cx);
        if auto_numbered {
            let msg = if i18n::language() == i18n::Language::Chinese {
                format!("已另存为「{}」（原名已存在，已自动编号）", snapshot.name)
            } else {
                format!(
                    "Saved copy as '{}' (auto-numbered to avoid duplicate)",
                    snapshot.name
                )
            };
            self.note(cx, &msg);
        } else if let Some(path) = &self.scene_file_path {
            self.note(
                cx,
                &format!("Scene revision saved ({})", path.display()),
            );
        } else {
            self.note(cx, "Scene revision saved");
        }
        Ok(())
    }
    fn note(&self, cx: &mut Cx, text: &str) {
        self.feedback_rejected.set(false);
        self.view.widget(cx, ids!(shortcuts)).set_visible(cx, false);
        self.view.widget(cx, ids!(feedback)).set_visible(cx, true);
        self.view.label(cx, ids!(feedback)).set_text(cx, &i18n::tr(text));
    }
    /// A refusal. It is shown like any note, and the next accepted edit takes it away again.
    fn reject(&self, cx: &mut Cx, text: &str) {
        self.note(cx, text);
        self.feedback_rejected.set(true);
    }
    fn show_shortcuts(&self, cx: &mut Cx) {
        self.feedback_rejected.set(false);
        self.view.label(cx, ids!(feedback)).set_text(cx, "");
        self.view.widget(cx, ids!(feedback)).set_visible(cx, false);
        self.view.widget(cx, ids!(shortcuts)).set_visible(cx, true);
    }
    fn text(&self, cx: &Cx, id: &[LiveId]) -> String {
        self.view.text_input(cx, id).text().trim().into()
    }
    fn number(&self, cx: &Cx, id: &[LiveId], label: &str) -> Result<f64, String> {
        self.text(cx, id)
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| format!("Enter a finite {label}"))
    }
    fn refresh(&mut self, cx: &mut Cx) -> Result<(), String> {
        let store = project();
        let palette = self.view.drop_down(cx, ids!(palette));
        let previous_asset = self
            .catalog
            .get(palette.selected_item())
            .map(|a| a.id.clone());
        self.catalog = store.assets().map_err(|e| e.to_string())?;
        self.saved = store.scenes().map_err(|e| e.to_string())?;
        for a in &self.catalog {
            self.pinned.insert(
                Revision {
                    id: a.id.clone(),
                    revision: a.revision,
                },
                a.clone(),
            );
        }
        self.view
            .drop_down(cx, ids!(palette))
            .set_labels(cx, self.catalog.iter().map(|a| a.name.clone()).collect());
        if let Some(i) = self
            .catalog
            .iter()
            .position(|a| Some(&a.id) == previous_asset.as_ref())
        {
            palette.set_selected_item(cx, i);
        }
        self.filter_assets(cx);
        let library = self.view.drop_down(cx, ids!(library));
        let disambiguated = crate::task_binding::disambiguated_scene_labels(&self.saved);
        library.set_labels(cx, disambiguated);
        if let Some(i) = self.saved.iter().position(|s| s.id == self.editor.scene.id) {
            library.set_selected_item(cx, i);
        }
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(delete_scene)),
            !self.editor.scene.id.is_empty() && self.editor.scene.revision > 0,
        );
        Ok(())
    }
    fn doc_menu_scene_indices(&self) -> Vec<usize> {
        let current = self.visible_scene();
        let dirty = self.editor.scene != self.baseline;
        self.saved
            .iter()
            .enumerate()
            .filter(|(_, scene)| {
                dirty || scene.id != current.id || scene.revision != current.revision
            })
            .map(|(i, _)| i)
            .collect()
    }

    fn sync_document_menu(&self, cx: &mut Cx) {
        let doc = self.view.drop_down(cx, ids!(doc_name));
        let mut labels = vec![self.visible_scene().name.clone()];
        let disambiguated = crate::task_binding::disambiguated_scene_labels(&self.saved);
        for i in self.doc_menu_scene_indices() {
            if let Some(label) = disambiguated.get(i) {
                labels.push(label.clone());
            }
        }
        doc.set_labels(cx, labels);
        doc.set_selected_item(cx, 0);
        doc.set_disabled(
            cx,
            self.model.is_some() || self.review_active() || self.saved.is_empty(),
        );
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(delete_scene)),
            !self.editor.scene.id.is_empty() && self.editor.scene.revision > 0,
        );
    }

    fn open_saved_scene_index(&mut self, cx: &mut Cx, index: usize) -> Result<(), String> {
        let target = self
            .saved
            .get(index)
            .ok_or("No saved scene selected")?
            .clone();
        let scene = match target.reference() {
            Some(pin) => project().scene_revision(&pin).unwrap_or(target),
            None => target,
        };
        let had_unsaved = self.editor.scene != self.baseline;
        let prev_name = self.editor.scene.name.clone();
        let opened_name = scene.name.clone();
        self.open(cx, scene);
        if let Some(i) = self.saved.iter().position(|s| s.id == self.editor.scene.id) {
            self.view.drop_down(cx, ids!(library)).set_selected_item(cx, i);
        }
        if had_unsaved {
            let msg = if i18n::language() == i18n::Language::Chinese {
                format!("已打开「{opened_name}」（已放弃「{prev_name}」的未保存修改）")
            } else {
                format!("Opened '{opened_name}' (unsaved edits in '{prev_name}' discarded)")
            };
            self.note(cx, &msg);
        } else {
            self.note(cx, "Layout opened");
        }
        Ok(())
    }

    fn cutaway_from_view(&mut self) {
        for id in self.cutaway_hidden.drain() {
            self.hidden.remove(&id);
        }
        let scene = &self.editor.scene;
        let viewer = self.camera().view_direction();
        let mut open_walls = std::collections::HashMap::new();
        let mut wall_fittings = Vec::new();
        for object in &scene.instances {
            let Some(assembly) = object.assembly.as_deref() else { continue };
            let Some(asset) = self.pinned.get(&object.asset) else {
                continue;
            };
            let name = object.name.to_lowercase();
            let wall = name
                .split(|c: char| !c.is_alphabetic())
                .any(|word| word == "wall");
            let roof = name.contains("ceiling") || name.contains("roof");
            // Check the complete imported part. A compound that includes the floor
            // must stay visible even when one of its colliders is a perimeter wall.
            let Some(mesh) = &asset.mesh else { continue };
            let (low, high) = mesh.bounds();
            let (sin, cos) = object.yaw_deg.to_radians().sin_cos();
            let (w, d, h) = (high[0] - low[0], high[1] - low[1], high[2] - low[2]);
            let size = [cos.abs() * w + sin.abs() * d, sin.abs() * w + cos.abs() * d];
            let (cx, cy) = ((low[0] + high[0]) * 0.5, (low[1] + high[1]) * 0.5);
            let center = [
                object.position_m[0] + cos * cx - sin * cy,
                object.position_m[1] + sin * cx + cos * cy,
            ];
            let mut blocks_view = roof
                && object.position_m[2] + low[2] > 1.8
                && h < 1.
                && size[0] > scene.room_m[0] * 0.6
                && size[1] > scene.room_m[1] * 0.6;
            let elevated = object.position_m[2] + low[2] > 0.15;
            if wall || (elevated && !roof) {
                for axis in 0..2 {
                    let distance = center[axis].abs();
                    if center[axis].signum() * viewer[axis] <= 0.15 { continue; }
                    let side = (assembly, axis, center[axis].is_sign_positive());
                    let span = scene.room_m[axis];
                    if wall && h > 1.5 && size[axis] < span * 0.04
                        && size[1-axis] > scene.room_m[1-axis] * 0.6 && distance > span * 0.42 {
                        open_walls.insert(side, distance - size[axis] * 0.5);
                        blocks_view = true;
                    } else {
                        // Cut the complete strip, including elevated items on a wall bench.
                        // The opposite furniture and separately placed assets stay in view.
                        let inner = distance - size[axis] * 0.5;
                        let outer = distance + size[axis] * 0.5;
                        let band = (span * 0.12).clamp(0.3, 1.0);
                        wall_fittings.push((side, inner, outer, band, &object.id));
                    }
                }
            }
            if blocks_view && self.hidden.insert(object.id.clone()) {
                self.cutaway_hidden.insert(object.id.clone());
            }
        }
        for (wall, inner, outer, depth, id) in wall_fittings {
            let Some(plane) = open_walls.get(&wall) else { continue };
            if inner >= plane - depth && outer <= plane + 0.25 && self.hidden.insert(id.clone()) {
                self.cutaway_hidden.insert(id.clone());
            }
        }
    }
    fn open(&mut self, cx: &mut Cx, scene: Scene) {
        self.scene_file_path = None;
        self.scene_camera = None;
        self.workspace.local_view = None;
        self.numeric_transform = None;
        self.hidden.clear();
        self.section = None;
        self.rule_selected = None;
        for obj in &scene.instances {
            if !self.pinned.contains_key(&obj.asset) {
                match project().asset_revision(&obj.asset) {
                    Ok(a) => {
                        self.pinned.insert(obj.asset.clone(), a);
                    }
                    Err(e) => self.note(cx, &e.to_string()),
                }
            }
        }
        self.cutaway_hidden.clear();
        if scene.instances.iter().any(|o| o.assembly.is_some()) {
            self.scene_camera = Some(Camera::architectural(scene.room_m, 2.6));
        }
        self.selected = scene.instances.first().map(|i| i.id.clone());
        self.baseline = scene.clone();
        self.editor.open(scene);
        if self.scene_camera.is_some() {
            self.cutaway_from_view();
        }
        self.candidate = None;
        self.review = Default::default();
        self.drag = None;
        if let Some(i) = self.saved.iter().position(|s| s.id == self.editor.scene.id) {
            self.view.drop_down(cx, ids!(library)).set_selected_item(cx, i);
        }
        self.sync(cx);
    }
    fn visible_scene(&self) -> &Scene {
        self.candidate.as_ref().unwrap_or(&self.editor.scene)
    }
    fn camera(&self) -> Camera {
        self.scene_camera
            .unwrap_or_else(|| Camera::new(self.visible_scene().room_m, self.top))
    }
    /// The one axis the transform handle shows: the Edit Mode tool's axis, or an axis typed during
    /// a pointer-following G, R or S. `None` shows every handle.
    pub(super) fn gizmo_constraint(&self, cx: &mut Cx) -> Option<gpu::Constraint> {
        if let Some(d) = &self.model {
            let panel = self
                .view
                .segmented_control(cx, ids!(mesh_axis))
                .borrow()
                .map_or(2, |control| control.selected);
            return d.constraint(self.workspace.tool, panel);
        }
        // A keyboard transform (G, R or S) and a drag on one handle both show only that handle, as in
        // Blender. A press on a handle that has not moved yet keeps the whole gizmo.
        let drag = self.drag.as_ref().filter(|drag| drag.modal || drag.moved)?;
        let gpu::GizmoPart::Axis(axis) = drag.handle else { return None };
        let obj = self.editor.scene.instances.iter().find(|o| o.id == drag.id)?;
        let direction = if drag.tool == ActiveTool::Scale
            || (drag.tool == ActiveTool::Rotate && axis != 2)
        {
            let (s, c) = obj.yaw_deg.to_radians().sin_cos();
            [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]][axis]
        } else {
            std::array::from_fn(|k| if k == axis { 1. } else { 0. })
        };
        let kind = match drag.tool {
            ActiveTool::Scale | ActiveTool::Rotate => drag.tool,
            _ => ActiveTool::Move,
        };
        // The guide line marks the axis a move or resize follows. A rotation ring needs none.
        Some(gpu::Constraint { axis, direction, kind, modal: drag.modal || kind != ActiveTool::Rotate })
    }

    fn initialize_layout(&mut self, cx: &mut Cx) {
            self.loaded = true;
            self.expanded = false;
            self.library_open = true;
            self.applied_lang_rev = i18n::language_revision();
            self.localize_template_form(cx);
            self.set_template_defaults(cx, 0);
            self.show_shortcuts(cx);
            match self.refresh(cx) {
                Ok(()) => self.open(cx, self.saved.first().cloned().unwrap_or_default()),
                Err(e) => self.note(cx, &e),
            }
    }

    fn registration_gizmos_active(&self) -> bool {
        self.model.is_none()
            && !self.review_active()
            && self.workspace.local_view.is_none()
            && (self.workspace.properties == workspace::Properties::Scene || self.registration_open)
    }

    fn sync_registration_fields(&self, cx: &mut Cx) {
        let s = self.visible_scene();
        self.view.text_input(cx, ids!(robot_start)).set_text(
            cx,
            &s.registration.robot_xy_yaw.map(|v| v.to_string()).join(" "),
        );
        self.view.text_input(cx, ids!(camera_poses)).set_text(
            cx,
            &s.registration
                .fixed_cameras
                .iter()
                .map(|(name, pose)| format!("{name} {}", pose.map(|v| v.to_string()).join(" ")))
                .collect::<Vec<_>>()
                .join("\n"),
        );
    }

    pub(super) fn toggle_fullscreen(&mut self, cx: &mut Cx) {
        self.expanded = !self.expanded;
        self.view.button(cx, ids!(focus_editor)).set_text(
            cx,
            if self.expanded {
                "‹   Studio"
            } else {
                "Fullscreen"
            },
        );
        self.sync(cx);
    }

    fn draw_frame(&mut self, cx: &mut Cx) {
        let constraint = self.gizmo_constraint(cx);
        let reg_handles = self.registration_gizmos_active();
        let viewport = self.view.model_viewport(cx, ids!(canvas));
        if let Some(mut v) = viewport.borrow_mut() {
            if let Some(d) = &self.model {
                v.mesh(cx, d);
                v.set_constraint(cx, constraint);
                v.set_registration_handles(cx, false);
                v.camera(cx, d.camera);
            } else {
                v.scene(
                    cx,
                    self.visible_scene(),
                    &self.pinned,
                    self.selected.as_deref(),
                    &self.hidden,
                    self.workspace.local_view.as_ref().map(|(id, _)| id.as_str()),
                    1.,
                    self.section,
                );
                v.set_constraint(cx, constraint);
                v.set_registration_handles(cx, reg_handles);
                v.camera(cx, self.camera());
            }
        };
    }
    fn object_at(&self, x: f64, y: f64) -> Option<usize> {
        pick_object(
            self.visible_scene(),
            &self.pinned,
            self.camera(),
            &self.viewport_hidden(),
            self.section,
            x,
            y,
        )
    }
    fn sync(&mut self, cx: &mut Cx) {
        if self.model.is_some() {
            self.model_sync(cx);
            return;
        }
        // Leaving Edit Mode, by any path, restores the tool that was active in Object Mode.
        if let Some(tool) = self.workspace.object_tool.take() {
            self.workspace.tool = tool;
        }
        if let Some((id, _)) = &self.workspace.local_view {
            if Some(id) != self.selected.as_ref() || self.review_active() || !self.visible_scene().instances.iter().any(|o| o.id == *id) {
                self.restore_room_view();
            }
        }
        self.model_panels(cx, false);
        let s = self.visible_scene();
        let mut selected = s
            .instances
            .iter()
            .position(|i| Some(&i.id) == self.selected.as_ref());
        if selected.is_none() && !s.instances.is_empty() {
            selected = Some(0);
        }
        let item = selected.map(|i| &s.instances[i]);
        let summary = if self.candidate.is_some() {
            format!(
                "Preview · {} objects · {} changed",
                s.instances.len(),
                changed_ids(&self.editor.scene, s).len()
            )
        } else {
            String::new()
        };
        self.view.label(cx, ids!(summary)).set_text(cx, &summary);
        let supports = self.supports();
        let support = self.view.drop_down(cx, ids!(support));
        let mut labels = vec![i18n::tr("Floor")];
        labels.extend(supports.iter().map(|(label, _)| label.clone()));
        support.set_labels(cx, labels.clone());
        let area = item.and_then(|i| i.start_area.as_ref());
        let selector = self.view.drop_down(cx, ids!(area_support));
        selector.set_labels(cx, labels);
        selector.set_selected_item(
            cx,
            area.and_then(|a| a.support.as_ref())
                .and_then(|link| supports.iter().position(|(_, s)| s == link))
                .map_or(0, |i| i + 1),
        );
        for (id, edge, axis) in [
            (ids!(area_x_min) as &[LiveId], 0, 0),
            (ids!(area_x_max), 1, 0),
            (ids!(area_y_min), 0, 1),
            (ids!(area_y_max), 1, 1),
        ] {
            let value = area
                .and_then(|a| a.bounds_m)
                .map(|b| b[edge][axis].to_string())
                .unwrap_or_default();
            self.view.text_input(cx, id).set_text(cx, &value);
        }
        self.view.label(cx, ids!(area_status)).set_text(
            cx,
            if area.is_some() {
                "Area defined · available in Run"
            } else {
                "No start area"
            },
        );
        support.set_selected_item(
            cx,
            item.and_then(|i| i.support.as_ref())
                .and_then(|link| supports.iter().position(|(_, s)| s == link))
                .map_or(0, |i| i + 1),
        );
        let issues = s.issues(&self.pinned);
        self.view.label(cx, ids!(validation)).set_text(
            cx,
            &issues
                .iter()
                .find(|issue| Some(issue.instance.as_str()) == item.map(|i| i.id.as_str()))
                .map(|issue| issue.message.clone())
                .unwrap_or_else(|| {
                    if issues.is_empty() {
                        "Geometry checks passed".into()
                    } else {
                        format!("{} layout issues", issues.len())
                    }
                }),
        );
        self.view
            .widget(cx, ids!(next_issue))
            .set_visible(cx, !issues.is_empty());
        let status = if self.candidate.is_some() {
            "Proposed layout"
        } else if self.editor.scene != self.baseline {
            "Unsaved edits"
        } else if s.revision == 0 {
            "New layout"
        } else {
            "Saved"
        };
        self.sync_document_menu(cx);
        let count = s.instances.len();
        let noun = if count == 1 { "object" } else { "objects" };
        self.view.label(cx, ids!(header)).set_text(
            cx,
            &format!(
                "Revision {}   ·   {count} {noun}   ·   {status}",
                s.revision
            ),
        );
        self.view.label(cx, ids!(viewpoint)).set_text(
            cx,
            if self.top {
                "Plan · 0.5 m grid · robot start in teal"
            } else {
                "3D · 0.5 m grid · robot start in teal"
            },
        );
        self.view
            .button(cx, ids!(top_view))
            .set_text(cx, if self.top { "3D view" } else { "Top view" });
        let p = item.map(|v| v.position_m).unwrap_or_default();
        for (id, value) in [
            (ids!(scene_name) as &[LiveId], s.name.clone()),
            (ids!(room_w), s.room_m[0].to_string()),
            (ids!(room_d), s.room_m[1].to_string()),
            (
                ids!(selected_name),
                item.map(|v| v.name.clone()).unwrap_or_default(),
            ),
        ] {
            self.view.text_input(cx, id).set_text(cx, &value);
        }
        self.sync_registration_fields(cx);
        let edit_pose = item.is_some() && (!self.review_active() || self.candidate.is_some());
        for (id, value) in [
            (ids!(x), p[0]),
            (ids!(y), p[1]),
            (ids!(z), p[2]),
            (ids!(yaw), item.map_or(0., |o| o.yaw_deg)),
            // Applied to the mesh when entered, so they always read as no further tilt or scale.
            (ids!(tilt_x), 0.),
            (ids!(tilt_y), 0.),
            (ids!(scale_x), 1.),
            (ids!(scale_y), 1.),
            (ids!(scale_z), 1.),
        ] {
            let input = self.view.value_input(cx, id);
            input.set_read_only(cx, !edit_pose);
            input.set_value(cx, value);
        }
        let bounds = item
            .and_then(|instance| self.pinned.get(&instance.asset))
            .and_then(|asset| {
                if let Some(mesh) = &asset.mesh {
                    Some(mesh.bounds())
                } else if asset.geometry.colliders.is_empty() {
                    None
                } else {
                    Some(
                        dorobot_studio_core::survey::mesh::Mesh::from_boxes(
                            &asset.geometry.colliders,
                        )
                        .bounds(),
                    )
                }
            });
        let top_height = self.view.label(cx, ids!(top_height));
        let selected_item = item.filter(|object| Some(&object.id) == self.selected.as_ref());
        top_height.set_visible(cx, selected_item.is_some());
        if let Some(object) = selected_item {
            let caption = if i18n::language() == i18n::Language::Chinese {
                "最高点离地"
            } else {
                "Top above floor"
            };
            let height_cm = bounds.map(|(_, hi)| (object.position_m[2] + hi[2]) * 100.0);
            let text = match height_cm.filter(|value| value.is_finite()) {
                Some(cm) => format!("{caption}  {cm:.2} cm"),
                None => format!("{caption}  —"),
            };
            top_height.set_text(cx, &text);
        }
        for (axis, id) in [ids!(size_x), ids!(size_y), ids!(size_z)]
            .into_iter()
            .enumerate()
        {
            let input = self.view.value_input(cx, id);
            input.set_read_only(cx, bounds.is_none() || self.review_active());
            input.set_value(cx, bounds.map_or(0., |(lo, hi)| hi[axis] - lo[axis]));
        }
        self.view
            .button(cx, ids!(apply_size))
            .set_enabled(cx, bounds.is_some() && !self.review_active());
        let pin = item
            .map(|instance| {
                let Some(asset) = self.pinned.get(&instance.asset) else {
                    return "Pinned asset missing".to_owned();
                };
                let revision = asset.revision;
                if let Some(mesh) = &asset.mesh {
                    format!("v{revision}  ·  {} faces", mesh.faces.len())
                } else {
                    let count = asset.geometry.colliders.len();
                    let unit = if count == 1 { "collider" } else { "colliders" };
                    format!("v{revision} · {count} {unit}")
                }
            })
            .unwrap_or_default();
        self.view.label(cx, ids!(pin)).set_text(cx, &pin);
        self.view.button(cx, ids!(mesh_edit)).set_enabled(cx, bounds.is_some() && !self.review_active());
        self.view
            .widget(cx, ids!(registration_panel))
            .set_visible(cx, self.registration_open);
        let pending = self.review_active();
        self.view
            .widget(cx, ids!(proposal_row))
            .set_visible(cx, pending);
        for id in [
            ids!(open_scene_file) as &[LiveId],
            ids!(new_scene),
            ids!(save),
            ids!(save_scene_btn),
            ids!(save_as),
            ids!(undo),
            ids!(redo),
            ids!(apply_room),
            ids!(apply_registration),
            ids!(snap),
            ids!(reload),
            ids!(propose),
            ids!(discard),
        ] {
            self.view.button(cx, id).set_enabled(cx, !pending);
        }
        self.view
            .button(cx, ids!(open_scene))
            .set_enabled(cx, !pending && !self.saved.is_empty());
        self.view
            .button(cx, ids!(add))
            .set_enabled(cx, !pending && !self.catalog.is_empty());
        self.view
            .widget(cx, ids!(apply))
            .set_visible(cx, self.candidate.is_some());
        self.view
            .button(cx, ids!(update))
            .set_enabled(cx, item.is_some() && (!pending || self.candidate.is_some()));
        for id in [
            ids!(remove) as &[LiveId],
            ids!(duplicate),
            ids!(area_save),
            ids!(area_clear),
        ] {
            self.view
                .button(cx, id)
                .set_enabled(cx, !pending && item.is_some());
        }
        self.view.button(cx, ids!(section_view)).set_text(
            cx,
            if self.section.is_some() {
                "Full room"
            } else {
                "Section"
            },
        );
        self.view.button(cx, ids!(hide_object)).set_text(
            cx,
            if item.is_some_and(|i| self.hidden.contains(&i.id)) {
                "Show"
            } else {
                "Hide"
            },
        );
        self.selected = item.map(|i| i.id.clone());
        self.workspace.selected_bounds = bounds;
        self.workspace_sync(cx);
        self.rule_fields(cx);
        self.review_labels(cx);
        self.draw_frame(cx);
    }
    fn supports(&self) -> Vec<(String, Support)> {
        let mut rows = vec![];
        for obj in &self.visible_scene().instances {
            if Some(&obj.id) == self.selected.as_ref() {
                continue;
            }
            if let Some(a) = self.pinned.get(&obj.asset) {
                for surface in &a.geometry.surfaces {
                    rows.push((
                        format!("{} / {}", obj.name, surface.name),
                        Support {
                            instance: obj.id.clone(),
                            surface: surface.name.clone(),
                        },
                    ));
                }
            }
        }
        rows
    }
    fn commit(&mut self, cx: &mut Cx, layout: Scene) {
        self.candidate = None;
        self.editor.change(layout);
        self.sync(cx);
        // The message of an earlier, refused input must not stand next to an accepted one.
        if self.feedback_rejected.get() {
            self.show_shortcuts(cx);
        }
    }
    /// Undo or Redo. A step that gave an object a new revision of its library asset (scale, tilt,
    /// Apply mesh) also changed what later placements use; that goes back and forth with the object.
    fn step_history(&mut self, cx: &mut Cx, redo: bool) -> Result<(), String> {
        let left = self.editor.scene.clone();
        if redo {
            self.editor.redo();
        } else {
            self.editor.undo();
        }
        let mut followed = Ok(None);
        for now in &self.editor.scene.instances {
            if let Some(was) = left.instances.iter().find(|i| i.id == now.id) {
                match project().follow_asset_history(&was.asset, &now.asset) {
                    Ok(None) => {}
                    other => followed = other.map_err(|e| e.to_string()),
                }
            }
        }
        if matches!(followed, Ok(Some(_))) {
            if let Err(e) = self.refresh(cx) {
                followed = Err(e);
            }
        }
        self.sync(cx);
        if let Some(asset) = followed? {
            self.note(
                cx,
                &format!(
                    "Library asset {} put back as well · library revision {}",
                    asset.name, asset.revision
                ),
            );
        }
        Ok(())
    }
    fn place(&mut self, cx: &mut Cx, position: [f64; 3], support: Option<Support>) -> Result<(), String> {
        let index = self.view.drop_down(cx, ids!(palette)).selected_item();
        let asset = self.catalog.get(index).ok_or("Choose an asset from the library")?;
        let mut layout = self.editor.scene.clone();
        let id = layout.place_on(asset, position, support).map_err(|e| e.to_string())?;
        self.selected = Some(id);
        self.commit(cx, layout);
        Ok(())
    }

    fn drop_point(&self, asset: &Asset, pixel: [f64; 2]) -> Result<DropPlacement, String> {
        use dorobot_studio_core::survey::scene::{validation::{snap_drop_axis, surface_drop}, viewport::pick_object_depth};
        let camera = self.camera();
        let scene = self.visible_scene();
        let floor = camera.plane_hit(pixel[0], pixel[1], 0.);
        let hit = pick_object_depth(scene, &self.pinned, camera, &self.viewport_hidden(), self.section, pixel[0], pixel[1]);
        if let Some((index, depth)) = hit {
            let parent = &scene.instances[index];
            if let Some(drop) = self.pinned.get(&parent.asset)
                .and_then(|p| surface_drop(parent, p, asset, camera, pixel, depth, self.grid)) {
                return Ok(drop);
            }
            if floor.is_none_or(|[x, y]| depth > camera.project([x, y, 0.])[2] + 1e-6) {
                return Err(format!("{} is in the way · aim at a clear tabletop or floor", parent.name));
            }
        }
        let [x, y] = floor.ok_or("Choose a view that shows the floor or tabletop")?;
        Ok(DropPlacement {
            position_m: [snap_drop_axis(x, self.grid), snap_drop_axis(y, self.grid), 0.],
            support: None, outline: None, target: "Room floor".into(), fits: true,
        })
    }

    fn clear_asset_preview(&self, cx: &mut Cx) {
        if let Some(mut v) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            v.set_drop_preview(cx, None, None);
        }
    }

    fn asset_placement_event(&mut self, cx: &mut Cx, event: &Event) -> bool {
        let Some(gesture) = &self.asset_placement else { return false };
        if matches!(event, Event::KeyDown(k) if k.key_code == KeyCode::Escape) || matches!(event, Event::WindowLostFocus(_)) {
            self.asset_placement = None;
            self.clear_asset_preview(cx);
            self.note(cx, "Placement canceled");
            return true;
        }
        let cursor = matches!(gesture, AssetPlacement::Cursor);
        let (abs, released) = match gesture {
            AssetPlacement::Drag(source) => match event.hits(cx, source.area()) {
                Hit::FingerMove(e) => (e.abs, false),
                Hit::FingerUp(e) if e.cancelled => {
                    self.asset_placement = None;
                    self.clear_asset_preview(cx);
                    self.note(cx, "Placement canceled");
                    return true;
                }
                Hit::FingerUp(e) => (e.abs, true),
                _ => return false,
            },
            AssetPlacement::Cursor => match event {
                Event::MouseMove(e) => (e.abs, false),
                Event::MouseDown(e) if e.button.is_primary() => (e.abs, true),
                Event::TouchUpdate(_) => match event.hits(cx, self.view.widget(cx, ids!(canvas)).area()) {
                    Hit::FingerDown(e) => (e.abs, false),
                    Hit::FingerMove(e) => (e.abs, false),
                    Hit::FingerUp(e) if !e.cancelled => (e.abs, true),
                    Hit::FingerUp(_) => {
                        self.asset_placement = None;
                        self.clear_asset_preview(cx);
                        self.note(cx, "Placement canceled");
                        return true;
                    }
                    _ => return false,
                },
                Event::MouseDown(_) | Event::KeyDown(_) => {
                    self.asset_placement = None;
                    self.clear_asset_preview(cx);
                    self.show_shortcuts(cx);
                    return false;
                }
                _ => return false,
            },
        };
        if released && !cursor {
            self.asset_placement = None;
            self.clear_asset_preview(cx);
        }
        if cursor {
            let area = self.view.widget(cx, ids!(canvas)).area().clipped_rect(cx);
            let over_tool = [ids!(tool_shelf) as &[LiveId], ids!(nav_zoom), ids!(tool_pan), ids!(tool_orbit), ids!(tool_frame)]
                .iter().any(|id| {
                    let tool = self.view.widget(cx, id);
                    tool.visible() && tool.area().clipped_rect(cx).contains(abs)
                });
            let over_compass = gpu::compass_hit(self.camera(), area.size.x, abs - area.pos).is_some();
            if !area.contains(abs) || over_tool || over_compass {
                self.clear_asset_preview(cx);
                if released {
                    self.asset_placement = None;
                    self.show_shortcuts(cx);
                }
                return false;
            }
        }
        let index = self.view.drop_down(cx, ids!(palette)).selected_item();
        let Some(asset) = self.catalog.get(index) else { return true };
        let name = asset.name.clone();
        let Some(pixel) = self.pixel(cx, abs) else {
            self.clear_asset_preview(cx);
            if released { self.show_shortcuts(cx); } else { self.note(cx, "Drag onto a tabletop or the room floor"); }
            return true;
        };
        let DropPlacement {position_m: pose, support, outline: surface, target, fits} = match self.drop_point(asset, pixel) {
            Ok(placement) => placement,
            Err(reason) => {
                self.clear_asset_preview(cx);
                self.note(cx, &reason);
                return true;
            }
        };
        if !released {
            let mut lower = [f64::INFINITY; 3];
            let mut upper = [f64::NEG_INFINITY; 3];
            for c in &asset.geometry.colliders {
                for k in 0..3 {
                    let center = pose[k] + c.center_m[k];
                    lower[k] = lower[k].min(center - c.size_m[k] * 0.5);
                    upper[k] = upper[k].max(center + c.size_m[k] * 0.5);
                }
            }
            let outline = lower[0].is_finite().then_some(gpu::DropOutline {lower, upper, surface, fits});
            if let Some(mut v) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
                v.set_drop_preview(cx, Some((asset, pose, fits)), outline);
            }
        }
        if !fits {
            self.note(cx, &format!("{name} does not fit here on {target}"));
        } else if released {
            match self.place(cx, pose, support) {
                Ok(()) => {
                    self.asset_placement = None;
                    self.clear_asset_preview(cx);
                    self.note(cx, &format!("Placed {name} on {target}"));
                }
                Err(error) => self.note(cx, &error),
            }
        } else {
            let action = if cursor { "Click" } else { "Release" };
            self.note(cx, &format!("{target} · {:.2} m · {action} to place {name}", pose[2]));
        }
        true
    }
    /// Blender sends shortcuts to the editor under the pointer. Keys stay with a text field being edited,
    /// and with a focused button, list or menu for the keys those use. Undo and redo work anywhere in the editor.
    fn shortcut_reaches_viewport(&self, cx: &Cx, k: &KeyEvent) -> bool {
        if cx.text_input_has_focus() || self.review_active() || self.context_menu.is_some() {
            return false;
        }
        // Leave keys to a visible widget outside the editor. A focus area that is no longer drawn,
        // such as a filtered Outliner row, counts as no focus.
        let focus = cx.key_focus().rect(cx);
        if focus.size.x > 0. && !self.view.area().rect(cx).contains(focus.center()) {
            return false;
        }
        let primary = k.modifiers.logo || k.modifiers.control;
        if primary {
            return k.key_code == KeyCode::KeyZ && !k.modifiers.alt;
        }
        self.pointer.is_some()
            && !matches!(
                k.key_code,
                KeyCode::Space
                    | KeyCode::ReturnKey
                    | KeyCode::NumpadEnter
                    | KeyCode::Escape
                    | KeyCode::ArrowUp
                    | KeyCode::ArrowDown
                    | KeyCode::ArrowLeft
                    | KeyCode::ArrowRight
                    | KeyCode::Home
                    | KeyCode::End
                    | KeyCode::PageUp
                    | KeyCode::PageDown
            )
    }

    /// G, R or S with the pointer over the viewport starts a transform that follows the pointer.
    pub(super) fn begin_modal_transform(&mut self) {
        let Some(start) = self.pointer else { return };
        let tool = self.workspace.tool;
        let Some(obj) = self.editor.scene.instances.iter().find(|o| {
            Some(&o.id) == self.selected.as_ref() && !self.hidden.contains(&o.id)
        }) else {
            return;
        };
        let handle = match tool {
            ActiveTool::Scale => gpu::GizmoPart::Uniform,
            ActiveTool::Rotate => gpu::GizmoPart::Axis(2),
            _ => gpu::GizmoPart::Plane(self.camera().grid_normal()),
        };
        self.drag = Some(Drag {
            before: self.editor.scene.clone(),
            id: obj.id.clone(),
            origin: obj.position_m,
            start,
            moved: false,
            stretch: [1.; 3],
            angle_deg: 0.,
            tool,
            handle,
            modal: true,
        });
    }

    pub(super) fn modal_transform_active(&self) -> bool {
        self.drag.as_ref().is_some_and(|drag| drag.modal) || self.modal_slide_active()
    }

    pub(super) fn modal_transform_moved(&self) -> bool {
        self.drag.as_ref().is_some_and(|drag| drag.modal && drag.moved) || self.modal_slide_moved()
    }

    fn follow_pointer(&mut self, cx: &mut Cx) {
        let Some(p) = self.pointer else { return };
        if self.modal_slide_active() {
            if let Err(e) = self.slide_to(cx, p) {
                self.note(cx, &e);
            }
        } else {
            self.drag_to(cx, p);
        }
    }

    /// X, Y or Z constrains a pointer-following move, scale or rotation about that axis.
    pub(super) fn constrain_modal_transform(&mut self, cx: &mut Cx, axis: usize) {
        if self.modal_slide_active() {
            // `numeric_key` already set the slide's axis; recompute from where it started.
            self.follow_pointer(cx);
            return;
        }
        let Some(drag) = self.drag.as_mut().filter(|drag| drag.modal) else { return };
        drag.handle = gpu::GizmoPart::Axis(axis);
        drag.stretch = [1.; 3];
        drag.angle_deg = 0.;
        let before = drag.before.clone();
        self.editor.scene = before;
        self.draw_frame(cx);
        if let Some(p) = self.pointer {
            self.drag_to(cx, p);
        }
    }

    /// Confirm or cancel a pointer-following transform. Returns whether one was active.
    pub(super) fn end_modal_transform(&mut self, cx: &mut Cx, confirm: bool) -> bool {
        if self.end_modal_slide(cx, confirm) {
            return true;
        }
        let Some(drag) = self.drag.take_if(|drag| drag.modal) else {
            return false;
        };
        if !(confirm && drag.moved) {
            self.editor.scene = drag.before;
            self.sync(cx);
        } else if drag.tool == ActiveTool::Scale {
            self.editor.scene = drag.before;
            if let Err(e) = self.resize_selected(cx, drag.stretch) {
                self.note(cx, &e);
            }
            self.draw_frame(cx);
        } else if drag.tool == ActiveTool::Rotate
            && matches!(drag.handle, gpu::GizmoPart::Axis(0 | 1))
        {
            let axis = match drag.handle {
                gpu::GizmoPart::Axis(k) => k,
                _ => 2,
            };
            self.editor.scene = drag.before;
            if let Err(e) = self.rotate_selected_axis(cx, axis, drag.angle_deg) {
                self.note(cx, &e);
            }
            self.draw_frame(cx);
        } else {
            let next = std::mem::replace(&mut self.editor.scene, drag.before);
            self.commit(cx, next);
        }
        true
    }

    /// Pointer input while G, R or S follows the pointer: moving previews, a click confirms and a
    /// right click or losing focus cancels. Keys reach `numeric_key`.
    fn modal_transform_input(&mut self, cx: &mut Cx, hit: &Hit) -> bool {
        if !self.modal_transform_active() {
            return false;
        }
        let confirm = match hit {
            Hit::FingerHoverIn(_) | Hit::FingerHoverOver(_) | Hit::FingerMove(_) => {
                self.follow_pointer(cx);
                return true;
            }
            Hit::FingerDown(e) if matches!(e.device, DigitDevice::Mouse { button: MouseButton::SECONDARY }) => false,
            Hit::FingerDown(e) if e.is_primary_hit() => true,
            // A middle press orbits or pans as usual while the transform keeps following the pointer.
            Hit::FingerDown(_) | Hit::FingerUp(_) => return true,
            Hit::KeyFocusLost(_) => false,
            _ => return false,
        };
        self.numeric_transform = None;
        self.view.widget(cx, ids!(transform_readout)).set_visible(cx, false);
        let moved = self.modal_transform_moved();
        self.end_modal_transform(cx, confirm);
        self.note(cx, if confirm && moved { "Transform applied · Undo to restore" } else { "Transform cancelled" });
        true
    }

    fn drag_registration_to(&mut self, cx: &mut Cx, point: [f64; 2], shift: bool) {
        let camera = self.camera();
        let grid = self.grid;
        let room = self.editor.scene.room_m;
        let Some(drag) = self.reg_drag.as_mut() else {
            return;
        };
        if !drag.moved && (point[0] - drag.start[0]).hypot(point[1] - drag.start[1]) < 3. {
            return;
        }
        drag.moved = true;
        let note = apply_registration_drag(
            camera,
            room,
            grid,
            &drag.target,
            drag.start,
            point,
            shift,
            drag.orig_robot,
            drag.orig_cam,
            &mut self.editor.scene.registration,
        );
        self.sync_registration_fields(cx);
        self.draw_frame(cx);
        if let Some(msg) = note {
            self.note(cx, &msg);
        }
    }

    /// Update the object being dragged by a handle, a click-drag or a pointer-following G, R or S.
    fn drag_to(&mut self, cx: &mut Cx, [x, y]: [f64; 2]) {
        let camera = self.camera();
        let Some(drag) = &mut self.drag else { return };
        let dx = x - drag.start[0];
        let dy = y - drag.start[1];
        let deadzone = if !drag.modal
            && drag.tool == ActiveTool::Select
            && matches!(drag.handle, gpu::GizmoPart::Plane(_))
        {
            8.
        } else {
            3.
        };
        if !drag.moved && dx.hypot(dy) < deadzone {
            return;
        }
        drag.moved = true;
        if let Some(obj) = self
            .editor
            .scene
            .instances
            .iter_mut()
            .find(|v| v.id == drag.id)
        {
            let snap = |n: f64| {
                if self.grid {
                    (n * 10.).round() / 10.
                } else {
                    n
                }
            };
            if drag.tool == ActiveTool::Scale {
                if let gpu::GizmoPart::Axis(k) = drag.handle {
                    let (p, q) = gpu::scale_handle(camera, obj.position_m, obj.yaw_deg, k);
                    let (u, v) = (q[0] - p[0], q[1] - p[1]);
                    let projection = (dx*u + dy*v) / u.hypot(v).max(1.);
                    drag.stretch[k] = (1. + projection / 38.).clamp(0.05, 20.);
                } else {
                    drag.stretch = [(dx / 120.).exp().clamp(0.05, 20.); 3];
                }
            } else if drag.tool == ActiveTool::Rotate {
                let angle = dx * 0.6;
                drag.angle_deg = angle;
                let rot_axis = match drag.handle {
                    gpu::GizmoPart::Axis(k) if k < 3 => k,
                    _ => 2,
                };
                if rot_axis == 2 {
                    if let Some(original) = drag.before.instances.iter().find(|o| o.id == obj.id) {
                        obj.yaw_deg = original.yaw_deg + angle;
                    }
                } else {
                    let (position, yaw, asset_pin) = (obj.position_m, obj.yaw_deg, obj.asset.clone());
                    self.preview_object_rotation_axis(cx, position, yaw, &asset_pin, rot_axis, angle);
                    return;
                }
            } else {
                match drag.handle {
                    gpu::GizmoPart::Axis(axis) => {
                        obj.position_m[axis] = snap(drag.origin[axis] + camera.axis_distance_at(drag.origin, axis, drag.start, [x, y]));
                    }
                    gpu::GizmoPart::Plane(normal) => {
                        let Some(delta) = camera.plane_delta(drag.origin, normal, drag.start, [x, y]) else { return };
                        for k in 0..3 {
                            if k != normal { obj.position_m[k] = snap(drag.origin[k] + delta[k]); }
                        }
                    }
                    gpu::GizmoPart::Uniform => return,
                }
            }
            let (position, yaw, stretch) = (obj.position_m, obj.yaw_deg, drag.stretch);
            self.preview_transform(cx, position, yaw, stretch);
        }
    }
    fn pixel(&self, cx: &Cx, abs: Vec2d) -> Option<[f64; 2]> {
        let area = self.view.widget(cx, ids!(canvas)).area().rect(cx);
        if area.size.x <= 0. || area.size.y <= 0. || !area.contains(abs) {
            return None;
        }
        Some(gpu::logical_point(area, abs))
    }
    fn actions(&mut self, cx: &mut Cx, a: &Actions) -> Result<(), String> {
        if self.view.button(cx, ids!(photo_map_dismiss)).clicked(a) {
            self.view.widget(cx, ids!(photo_map_bar)).set_visible(cx, false);
            self.show_shortcuts(cx);
            self.view.redraw(cx);
            return Ok(());
        }
        // Enter already ends editing a text field. Esc does too in Blender, so the viewport gets the keys back.
        if a.iter().filter_map(|action| action.as_widget_action())
            .any(|action| matches!(action.cast::<TextInputAction>(), TextInputAction::Escaped))
        {
            cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
        }
        let command = self.menu_command(cx, a);
        self.dispatch_command(cx, a, command)
    }
    fn dispatch_command(&mut self, cx: &mut Cx, a: &Actions, command: Option<LiveId>) -> Result<(), String> {
        self.workspace.command = command;
        if command == Some(id!(nano_training_room)) {
            let scene = project().training_room().map_err(|e| e.to_string())?;
            self.refresh(cx)?;
            if self.editor.scene != self.baseline || self.review_active() || self.model.is_some() {
                self.note(cx, &format!("已准备「{}」。当前草稿仍打开，保存后可从场景库切换。", scene.name));
            } else {
                self.starter_dismissed = true;
                self.open(cx, scene);
                self.note(cx, "训练场景已就绪。打开任务，选择红方块搬运训练。");
            }
            return Ok(());
        }
        if command == Some(id!(tabletop_photo)) {
            return self.start_tabletop(cx, None, tabletop::Mode::Review);
        }
        if command == Some(id!(update_workcell)) {
            return self.start_tabletop(cx, None, tabletop::Mode::Update);
        }
        if command == Some(id!(save_workcell)) {
            return self.save_scene_or_dialog(cx, true);
        }
        if self.view.button(cx, ids!(starter_dismiss)).clicked(a) {
            self.starter_dismissed = true;
            self.sync(cx);
            return Ok(());
        }
        if self.view.button(cx, ids!(starter_skip)).clicked(a) {
            let p = project();
            let _ = p.ensure_default_scenes();
            self.refresh(cx)?;
            let preferred = self
                .saved
                .iter()
                .find(|s| s.name.contains("Tabletop"))
                .or_else(|| self.saved.first())
                .cloned();
            if let Some(scene) = preferred {
                self.starter_dismissed = true;
                self.open(cx, scene);
            }
            return Ok(());
        }
        if self.view.button(cx, ids!(delete_scene)).clicked(a) {
            if !self.editor.scene.id.is_empty() && self.editor.scene.revision > 0 {
                let id = self.editor.scene.id.clone();
                let removed = self.editor.scene.name.clone();
                project().delete_scene(&id).map_err(|e| e.to_string())?;
                self.refresh(cx)?;
                let next = self.saved.first().cloned().unwrap_or_default();
                self.open(cx, next);
                let msg = if i18n::language() == i18n::Language::Chinese {
                    format!("已删除场景「{removed}」")
                } else {
                    format!("Deleted scene '{removed}'")
                };
                self.note(cx, &msg);
            }
            return Ok(());
        }
        if self.view.button(cx, ids!(starter_cube)).clicked(a) {
            self.view.drop_down(cx, ids!(primitive)).set_selected_item(cx, 0);
            self.workspace.command = Some(id!(mesh_create));
        } else if self.view.button(cx, ids!(starter_photo)).clicked(a) {
            self.workspace.command = Some(id!(photo_import));
        }
        if let Some(index) = self.view.drop_down(cx, ids!(doc_name)).selected(a) {
            self.view
                .drop_down(cx, ids!(doc_name))
                .set_selected_item(cx, 0);
            if index > 0 && self.model.is_none() && !self.review_active() {
                if let Some(saved_idx) = self.doc_menu_scene_indices().get(index - 1).copied() {
                    self.view
                        .drop_down(cx, ids!(library))
                        .set_selected_item(cx, saved_idx);
                    self.open_saved_scene_index(cx, saved_idx)?;
                }
            }
            return Ok(());
        }
        if let Some(index) = self.view.drop_down(cx, ids!(library)).selected(a) {
            if self.model.is_none() && !self.review_active() {
                self.open_saved_scene_index(cx, index)?;
            }
            return Ok(());
        }
        if self.model.is_none() && !self.review_active() && self.template_actions(cx, a) {
            return Ok(());
        }
        if self.workspace_actions(cx, a)? {
            return Ok(());
        }
        let library_requested = self.workspace.command == Some(id!(show_library));
        let save_as_requested = self.workspace.command == Some(id!(open_save_as));
        let open_file_requested = self.workspace.command == Some(id!(open_scene_file));
        if open_file_requested {
            self.open_scene_file_dialog(cx);
            return Ok(());
        }
        if library_requested {
            self.library_open = !self.library_open;
            self.sync(cx);
            return Ok(());
        }
        if save_as_requested {
            self.library_open = true;
            self.sync(cx);
            self.save_scene_or_dialog(cx, true)?;
            return Ok(());
        }
        if self.workspace.command == Some(id!(toggle_ai_drawer)) {
            self.note(cx, "Use Studio Agent (⌘J) to edit the scene with AI");
            return Ok(());
        }
        if self.view.button(cx, ids!(focus_editor)).clicked(a) {
            self.toggle_fullscreen(cx);
            return Ok(());
        }
        if self.model_actions(cx, a)? {
            return Ok(());
        }
        if !self.review_active()
            && (self
                .view
                .text_input(cx, ids!(scene_name))
                .changed(a)
                .is_some()
                || self
                    .view
                    .text_input(cx, ids!(scene_name))
                    .returned(a)
                    .is_some())
        {
            let mut draft = self.editor.scene.clone();
            draft.name = self.text(cx, ids!(scene_name));
            self.editor.change(draft);
            if self
                .view
                .text_input(cx, ids!(scene_name))
                .returned(a)
                .is_some()
            {
                self.sync(cx);
            }
        }
        let click = |id: &[LiveId]| {
            self.view.button(cx, id).clicked(a)
                || self
                    .workspace
                    .command
                    .is_some_and(|c| Some(&c) == id.last())
        };
        if !self.review_active() && click(ids!(reload)) {
            self.refresh(cx)?;
            self.sync(cx);
            self.note(cx, "Library refreshed");
            return Ok(());
        }
        if click(ids!(top_view)) {
            self.top = !self.top;
            self.scene_camera = None;
            self.sync(cx);
            return Ok(());
        }
        if click(ids!(cancel)) {
            self.review = Default::default();
            self.candidate = None;
            self.sync(cx);
            self.note(cx, "Proposal discarded");
            return Ok(());
        }
        if click(ids!(apply)) {
            if let (Some(mut s), Some(mut source)) =
                (self.candidate.take(), self.review.source.take())
            {
                source.affected = changed_ids(&self.editor.scene, &s);
                self.review = Default::default();
                if source.affected.is_empty() {
                    self.sync(cx);
                    return Err("The reviewed layout is unchanged".into());
                }
                s.edit_history.push(source);
                self.commit(cx, s);
                self.note(cx, "Proposal applied");
            }
            return Ok(());
        }
        if click(ids!(confirm_reference)) {
            return self.confirm_reference(cx);
        }
        if !self.review_active() && click(ids!(propose)) {
            let text = self.text(cx, ids!(instruction));
            let provider = self
                .view
                .drop_down(cx, ids!(proposal_provider))
                .selected_item();
            if provider != 0 {
                return self.request_edit(
                    cx,
                    if provider == 1 {
                        "codex"
                    } else {
                        "octos-deepseek"
                    },
                    &text,
                );
            }
            let assets = if text.to_lowercase().trim_start().starts_with("move ") {
                self.pinned.values().cloned().collect::<Vec<_>>()
            } else {
                self.catalog.clone()
            };
            self.candidate = None;
            let result = self.editor.scene.propose(&text, &assets);
            match result {
                Ok(scene) => {
                    self.review.source = Some(EditSource::local(text, &self.editor.scene, &scene));
                    self.candidate = Some(scene);
                    self.sync(cx);
                    self.note(cx, "Review the local library match");
                }
                Err(e) => {
                    self.sync(cx);
                    return Err(e.to_string());
                }
            }
            return Ok(());
        }
        if self.review_active() && self.candidate.is_none() {
            return Ok(());
        }
        let name_field = self.view.text_input(cx, ids!(selected_name));
        if name_field.escaped(a) {
            // Escape abandons the rename. A later position or yaw edit reads this field, so it
            // must show the object's real name again.
            let name = self
                .visible_scene()
                .instances
                .iter()
                .find(|o| Some(&o.id) == self.selected.as_ref())
                .map(|o| o.name.clone())
                .unwrap_or_default();
            name_field.set_text(cx, &name);
            return Ok(());
        }
        let pose = [ids!(x), ids!(y), ids!(z), ids!(yaw)].map(|id| self.view.value_input(cx, id));
        let pose_ended = pose.iter().any(|input| input.ended(a).is_some());
        let position = [pose[0].value(), pose[1].value(), pose[2].value()];
        let yaw = pose[3].value();
        if pose.iter().any(|input| input.changed(a).is_some()) && !pose_ended {
            self.preview_transform(cx, position, yaw, [1.; 3]);
            return Ok(());
        }
        if click(ids!(update))
            || pose_ended
            || self
                .view
                .text_input(cx, ids!(selected_name))
                .returned(a)
                .is_some()
        {
            let name = self.text(cx, ids!(selected_name));
            if name.is_empty() {
                self.sync(cx);
                return Err("Name the instance".into());
            }
            let mut s = self.visible_scene().clone();
            let id = self.selected.as_ref().ok_or("Select an object")?;
            let obj = s
                .instances
                .iter_mut()
                .find(|o| &o.id == id)
                .ok_or("Select an object")?;
            obj.name = name;
            obj.position_m = position;
            obj.yaw_deg = yaw;
            if &s == self.visible_scene() {
                self.draw_frame(cx);
                return Ok(());
            }
            if self.candidate.is_some() {
                if Some(&s) != self.candidate.as_ref() {
                    let source = self
                        .review
                        .source
                        .as_mut()
                        .ok_or("Missing proposal source")?;
                    if !source.operator_adjusted.contains(id) {
                        source.operator_adjusted.push(id.clone());
                    }
                    self.candidate = Some(s);
                    self.sync(cx);
                    self.note(cx, "Preview pose updated");
                }
            } else {
                self.commit(cx, s);
            }
            return Ok(());
        }
        if self.candidate.is_some() {
            return Ok(());
        }
        if self.rule_actions(cx, a)? {
            return Ok(());
        }
        let click = |id: &[LiveId]| {
            self.view.button(cx, id).clicked(a)
                || self
                    .workspace
                    .command
                    .is_some_and(|c| Some(&c) == id.last())
        };
        if click(ids!(open_scene)) {
            let index = self.view.drop_down(cx, ids!(library)).selected_item();
            self.open_saved_scene_index(cx, index)?;
            return Ok(());
        }
        if click(ids!(open_scene_file)) {
            self.open_scene_file_dialog(cx);
            return Ok(());
        }
        if click(ids!(new_scene)) || click(ids!(discard)) {
            let had_unsaved = !click(ids!(discard)) && self.editor.scene != self.baseline;
            let prev_name = self.editor.scene.name.clone();
            let scene = if click(ids!(new_scene)) {
                let mut fresh = Scene::default();
                fresh.name = project().unique_scene_name(&fresh.name);
                fresh
            } else {
                match self.baseline.reference() {
                    Some(pin) => project().scene_revision(&pin).map_err(|e| e.to_string())?,
                    None => Scene::default(),
                }
            };
            self.open(cx, scene);
            if had_unsaved {
                let msg = if i18n::language() == i18n::Language::Chinese {
                    format!("已新建空白场景（已放弃「{prev_name}」的未保存修改）")
                } else {
                    format!("Opened new room (unsaved edits in '{prev_name}' discarded)")
                };
                self.note(cx, &msg);
            } else {
                self.note(cx, "Layout opened");
            }
            return Ok(());
        }
        if click(ids!(save)) || click(ids!(save_scene_btn)) || click(ids!(save_as)) {
            self.save_scene_or_dialog(cx, click(ids!(save_as)))?;
            return Ok(());
        }
        if click(ids!(snap)) {
            let index = self.view.drop_down(cx, ids!(support)).selected_item();
            let link = index
                .checked_sub(1)
                .and_then(|k| self.supports().get(k).map(|(_, link)| link.clone()));
            let id = self.selected.as_ref().ok_or("Select an object")?;
            let mut next = self.editor.scene.clone();
            next.snap_to(id, link, &self.pinned)
                .map_err(|e| e.to_string())?;
            self.commit(cx, next);
            return Ok(());
        }
        if click(ids!(area_save)) || click(ids!(area_clear)) {
            let id = self.selected.as_ref().ok_or("Select an object")?;
            let mut next = self.editor.scene.clone();
            let index = next
                .instances
                .iter()
                .position(|i| &i.id == id)
                .ok_or("Select an object")?;
            let area = if click(ids!(area_save)) {
                let fields = [
                    ids!(area_x_min) as &[LiveId],
                    ids!(area_y_min),
                    ids!(area_x_max),
                    ids!(area_y_max),
                ];
                let bounds_m = if fields.iter().all(|f| self.text(cx, f).is_empty()) {
                    None
                } else {
                    let n = |field| self.number(cx, field, "area boundary in metres");
                    Some([
                        [n(fields[0])?, n(fields[1])?],
                        [n(fields[2])?, n(fields[3])?],
                    ])
                };
                let support = self
                    .view
                    .drop_down(cx, ids!(area_support))
                    .selected_item()
                    .checked_sub(1)
                    .map(|i| {
                        self.supports()
                            .get(i)
                            .map(|(_, s)| s.clone())
                            .ok_or("Select a support")
                    })
                    .transpose()?;
                let area = StartArea { support, bounds_m };
                next.start_area_outline(&next.instances[index], &area, &self.pinned)
                    .map_err(|e| e.to_string())?;
                Some(area)
            } else {
                None
            };
            next.instances[index].start_area = area;
            self.commit(cx, next);
            return Ok(());
        }
        if click(ids!(next_issue)) {
            let issues = self.editor.scene.issues(&self.pinned);
            // Step on from the issue shown last while its object is still selected, so that an
            // object with two issues does not stop the round at its second one.
            let i = self
                .inspected_issue
                .as_ref()
                .filter(|(n, v)| {
                    Some(&v.instance) == self.selected.as_ref() && issues.get(*n) == Some(v)
                })
                .map(|(n, _)| *n)
                .or_else(|| {
                    issues
                        .iter()
                        .position(|v| Some(&v.instance) == self.selected.as_ref())
                })
                .map_or(0, |n| (n + 1) % issues.len().max(1));
            if let Some(issue) = issues.get(i) {
                self.selected = Some(issue.instance.clone());
                self.inspected_issue = Some((i, issue.clone()));
                self.sync(cx);
                self.note(cx, &issue.message);
            }
            return Ok(());
        }
        if click(ids!(undo)) || click(ids!(redo)) {
            let redo = !click(ids!(undo));
            return self.step_history(cx, redo);
        }
        if click(ids!(add)) {
            let index = self.view.drop_down(cx, ids!(palette)).selected_item();
            let position = self
                .catalog
                .get(index)
                .map_or([0.; 3], |asset| self.new_object_position(cx, asset));
            return self.place(cx, position, None);
        }
        let mut s = self.editor.scene.clone();
        if click(ids!(registration_mode)) {
            self.registration_open = !self.registration_open;
            self.sync(cx);
            return Ok(());
        }
        if click(ids!(apply_registration)) {
            fn numbers<const N: usize>(input: &str) -> Result<[f64; N], String> {
                input
                    .split_whitespace()
                    .map(|part| {
                        part.parse::<f64>()
                            .ok()
                            .filter(|v| v.is_finite())
                            .ok_or_else(|| "Pose coordinates must be finite numbers".to_string())
                    })
                    .collect::<Result<Vec<_>, _>>()?
                    .try_into()
                    .map_err(|_| format!("Enter {N} pose coordinates"))
            }
            let mut reg = Registration {
                robot_xy_yaw: numbers(&self.text(cx, ids!(robot_start)))?,
                ..Default::default()
            };
            for line in self
                .text(cx, ids!(camera_poses))
                .lines()
                .filter(|line| !line.trim().is_empty())
            {
                let (name, values) = line
                    .trim()
                    .split_once(char::is_whitespace)
                    .ok_or("Enter a camera name and six pose coordinates")?;
                if reg
                    .fixed_cameras
                    .insert(name.into(), numbers(values)?)
                    .is_some()
                {
                    return Err(format!("Duplicate fixed camera name {name}"));
                }
            }
            reg.check(s.room_m).map_err(|e| e.to_string())?;
            s.registration = reg;
            self.commit(cx, s);
            self.note(
                cx,
                "Registration applied. Save a scene revision to use it in a task.",
            );
            return Ok(());
        }
        if click(ids!(apply_room)) {
            s.room_m = [
                self.number(cx, ids!(room_w), "room width")?,
                self.number(cx, ids!(room_d), "room depth")?,
            ];
            if s.room_m.iter().any(|n| *n <= 0.) {
                return Err("Room dimensions must be positive".into());
            }
            self.commit(cx, s);
            return Ok(());
        }
        let Some(index) = s
            .instances
            .iter()
            .position(|i| Some(&i.id) == self.selected.as_ref())
        else {
            return Ok(());
        };
        if click(ids!(remove)) {
            let removed = s.instances.remove(index);
            s.rules.retain(|r| r.instance.as_ref() != Some(&removed.id));
        } else if click(ids!(duplicate)) {
            let original = s.instances[index].clone();
            let a = self
                .pinned
                .get(&original.asset)
                .ok_or("Pinned asset is missing")?;
            let [x, y, z] = original.position_m;
            self.selected = Some(
                s.place(a, [x + 0.15, y + 0.15, z])
                    .map_err(|e| e.to_string())?,
            );
            let duplicate = s.instances.last_mut().unwrap();
            duplicate.yaw_deg = original.yaw_deg;
            duplicate.start_area = original.start_area;
            duplicate.collection = original.collection;
        } else {
            return Ok(());
        }
        self.commit(cx, s);
        Ok(())
    }
}

impl Widget for SceneEditorPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        self.poll_tabletop(cx);
        if self.asset_placement_event(cx, event) { return; }
        if self.context_menu.is_some() {
            self.handle_viewport_menu(cx, event, scope);
            return;
        }
        if self.room_photo.is_some() {
            self.photo_event(cx, event, scope);
            return;
        }
        let palette = self.view.command_palette(cx, ids!(tool_search));
        if palette.is_open() {
            let actions = cx.capture_actions(|cx| self.view.widget(cx, ids!(tool_search)).handle_event(cx, event, scope));
            if let Err(error) = self.actions(cx, &actions) {
                self.reject(cx, &error);
            }
            return;
        }
        if let Event::KeyDown(k) = event {
            if k.key_code == KeyCode::KeyS && (k.modifiers.logo || k.modifiers.control) {
                let focus = cx.key_focus().rect(cx);
                if focus.size.x > 0. && self.view.area().clipped_rect(cx).contains(focus.center()) {
                    if self.model.is_some() || self.numeric_transform.is_some() {
                        self.note(cx, "Finish the current edit to save the scene");
                    } else if self.review_active() {
                        self.note(cx, "Finish reviewing the proposed changes to save the scene");
                    } else if let Err(error) = self.save_scene_or_dialog(cx, k.modifiers.shift) {
                        self.reject(cx, &error);
                    }
                    return;
                }
            }
        }
        if matches!(event, Event::KeyDown(k) if k.key_code == KeyCode::F3)
            && self.numeric_transform.is_none() && !self.review_active()
        {
            let focus = cx.key_focus().rect(cx);
            if focus.size.x > 0. && self.view.area().rect(cx).contains(focus.center()) {
                self.open_tool_search(cx);
                return;
            }
        }
        if self.amount_pointer(cx, event) || self.browser_pointer(cx, event) || self.workspace_pointer(cx, event) {
            return;
        }
        self.poll_edit(cx);
        // A click outside the text field being edited ends the edit, as in Blender. A widget the
        // click lands on can still take focus itself while this event is dispatched.
        if let Event::MouseDown(e) = event {
            if cx.text_input_has_focus() && !cx.key_focus().rect(cx).contains(e.abs) {
                cx.set_key_focus(Area::Empty);
            }
        }
        if let Err(e) = self.model_files(cx, event) {
            self.reject(cx, &e);
        }

        let tile = self.view.widget(cx, ids!(palette_tile));
        if self.model.is_none() && !self.review_active()
            && matches!(event.hits(cx, tile.area()), Hit::FingerDown(e) if e.is_primary_hit()) {
            self.asset_placement = Some(AssetPlacement::Drag(tile));
            self.note(cx, "Drag onto a tabletop or the room floor");
            return;
        }
        let a = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        if self.view.button(cx, ids!(starter_agent)).clicked(&a)
            || self.view.button(cx, ids!(ai_drawer_btn)).clicked(&a)
        {
            if self.view.button(cx, ids!(starter_agent)).clicked(&a) {
                self.starter_dismissed = true;
                self.sync(cx);
            }
            cx.extend_actions(a);
            return;
        }
        let dropdown_selected = a
            .iter()
            .filter_map(|action| action.as_widget_action())
            .any(|action| matches!(action.cast::<DropDownAction>(), DropDownAction::Select(_)));
        if let Err(e) = self.actions(cx, &a) {
            self.reject(cx, &e);
        }
        if self.review_active() || dropdown_selected {
            return;
        }
        let frame = self.view.widget(cx, ids!(canvas)).area();
        let mut hit = event.hits(cx, frame);
        match &hit {
            Hit::FingerHoverIn(e) | Hit::FingerHoverOver(e) => self.pointer = self.pixel(cx, e.abs),
            Hit::FingerMove(e) => self.pointer = self.pixel(cx, e.abs),
            Hit::FingerHoverOut(_) => self.pointer = None,
            _ => {}
        }
        if let (Hit::Nothing, Event::KeyDown(k)) = (&hit, event) {
            if self.shortcut_reaches_viewport(cx, k) {
                cx.set_key_focus(frame);
                hit = Hit::KeyDown(k.clone());
            }
        }
        if self.modal_transform_input(cx, &hit) {
            return;
        }
        if let Hit::FingerDown(e) = &hit {
            if matches!(e.device, DigitDevice::Mouse {button: MouseButton::SECONDARY})
                && self.numeric_transform.is_none()
                && !self.model.as_ref().is_some_and(|d| matches!(d.box_select, Some(modeling::BoxSelect::Drag { .. })))
            {
                self.open_viewport_menu(cx, e.abs);
                return;
            }
        }
        if self.viewport_input(cx, &hit, frame) {
            return;
        }
        match hit {
            Hit::FingerDown(e) => {
                let Some([x, y]) = self.pixel(cx, e.abs) else {
                    return;
                };
                cx.set_key_focus(frame);
                if self.registration_gizmos_active() {
                    if let Some(target) = pick_registration_marker(
                        self.camera(),
                        &self.editor.scene.registration,
                        [x, y],
                    ) {
                        let orig_cam = match &target {
                            RegTarget::FixedCamera(name) => {
                                self.editor.scene.registration.fixed_cameras.get(name).copied()
                            }
                            _ => None,
                        };
                        self.reg_drag = Some(RegDrag {
                            before: self.editor.scene.clone(),
                            target,
                            start: [x, y],
                            orig_robot: self.editor.scene.registration.robot_xy_yaw,
                            orig_cam,
                            moved: false,
                        });
                        if !self.registration_open {
                            self.registration_open = true;
                            self.view
                                .widget(cx, ids!(registration_panel))
                                .set_visible(cx, true);
                        }
                        return;
                    }
                }
                if let Some(obj) = self
                    .editor
                    .scene
                    .instances
                    .iter()
                    .find(|o| Some(&o.id) == self.selected.as_ref())
                {
                    if let Some(handle) = gpu::gizmo_hit(
                        self.camera(),
                        obj.position_m,
                        x,
                        y,
                        self.workspace.tool,
                        false,
                        obj.yaw_deg,
                        None,
                    )
                    .filter(|_| {
                        matches!(
                            self.workspace.tool,
                            ActiveTool::Select
                                | ActiveTool::Move
                                | ActiveTool::Rotate
                                | ActiveTool::Scale
                        ) && !obj.viewport_click_through && !self.hidden.contains(&obj.id)
                    }) {
                        self.drag = Some(Drag {
                            before: self.editor.scene.clone(),
                            id: obj.id.clone(),
                            origin: obj.position_m,
                            start: [x, y],
                            moved: false,
                            stretch: [1.; 3],
                            angle_deg: 0.,
                            tool: self.workspace.tool,
                            handle,
                            modal: false,
                        });
                        return;
                    }
                }
                let Some(i) = self.object_at(x, y) else {
                    return;
                };
                let obj = &self.editor.scene.instances[i];
                let handle = if self.workspace.tool == ActiveTool::Scale {
                    gpu::GizmoPart::Uniform
                } else {
                    gpu::GizmoPart::Plane(self.camera().grid_normal())
                };
                self.selected = Some(obj.id.clone());
                self.drag = Some(Drag {
                    start: [x, y],
                    moved: false,
                    stretch: [1.; 3],
                    angle_deg: 0.,
                    tool: self.workspace.tool,
                    before: self.editor.scene.clone(),
                    id: obj.id.clone(),
                    origin: obj.position_m,
                    handle,
                    modal: false,
                });
                self.sync(cx);
            }
            Hit::FingerMove(e) => {
                if let Some(p) = self.pixel(cx, e.abs) {
                    if self.reg_drag.is_some() {
                        self.drag_registration_to(cx, p, e.modifiers.shift);
                    } else {
                        self.drag_to(cx, p);
                    }
                }
            }
            Hit::FingerUp(e) => {
                if let Some(reg) = self.reg_drag.take() {
                    if e.cancelled || !reg.moved {
                        self.editor.scene = reg.before;
                        self.sync(cx);
                    } else {
                        let next = std::mem::replace(&mut self.editor.scene, reg.before);
                        self.commit(cx, next);
                        self.note(cx, "Room registration updated · Undo to restore");
                    }
                    return;
                }
                if let Some(drag) = self.drag.take() {
                    if e.cancelled {
                        self.editor.scene = drag.before;
                        self.sync(cx);
                        return;
                    }
                    if !drag.moved {
                        return;
                    }
                    if drag.tool == ActiveTool::Scale {
                        if let Err(e) = self.resize_selected(cx, drag.stretch) {
                            self.note(cx, &e);
                        }
                        self.draw_frame(cx);
                        return;
                    }
                    if drag.tool == ActiveTool::Rotate
                        && matches!(drag.handle, gpu::GizmoPart::Axis(0 | 1))
                    {
                        let axis = match drag.handle {
                            gpu::GizmoPart::Axis(k) => k,
                            _ => 2,
                        };
                        self.editor.scene = drag.before;
                        if let Err(e) = self.rotate_selected_axis(cx, axis, drag.angle_deg) {
                            self.note(cx, &e);
                        }
                        self.draw_frame(cx);
                        return;
                    }
                    let next = std::mem::replace(&mut self.editor.scene, drag.before);
                    self.commit(cx, next);
                }
            }
            Hit::KeyDown(k) => {
                if k.key_code == KeyCode::Escape && self.reg_drag.is_some() {
                    self.editor.scene = self.reg_drag.take().unwrap().before;
                    self.sync(cx);
                    self.note(cx, "Registration drag cancelled");
                } else if k.key_code == KeyCode::Escape && self.drag.is_some() {
                    self.editor.scene = self.drag.take().unwrap().before;
                    self.sync(cx);
                } else if k.key_code == KeyCode::KeyZ && (k.modifiers.logo || k.modifiers.control) {
                    if let Err(e) = self.step_history(cx, k.modifiers.shift) {
                        self.reject(cx, &e);
                    }
                } else if matches!(k.key_code, KeyCode::Delete | KeyCode::Backspace) {
                    let mut next = self.editor.scene.clone();
                    next.instances
                        .retain(|i| Some(&i.id) != self.selected.as_ref());
                    // As with the Delete button, the object's experiment ranges go with it.
                    if let Some(id) = &self.selected {
                        next.rules.retain(|r| r.instance.as_ref() != Some(id));
                    }
                    self.commit(cx, next);
                } else if matches!(k.key_code, KeyCode::ArrowLeft | KeyCode::ArrowRight) {
                    let items = &self.editor.scene.instances;
                    if let Some(i) = items
                        .iter()
                        .position(|o| Some(&o.id) == self.selected.as_ref())
                    {
                        let next = if k.key_code == KeyCode::ArrowRight {
                            (i + 1) % items.len()
                        } else {
                            (i + items.len() - 1) % items.len()
                        };
                        self.selected = Some(items[next].id.clone());
                        self.sync(cx);
                    }
                }
            }
            _ => {}
        }
    }
    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        if !self.loaded {
            self.initialize_layout(cx);
        } else {
            let lang_rev = i18n::language_revision();
            if self.applied_lang_rev != lang_rev {
                self.applied_lang_rev = lang_rev;
                self.localize_template_form(cx);
                if self.model.is_some() {
                    self.view
                        .drop_down(cx, ids!(mesh_tools))
                        .set_labels(cx, i18n::tr_list(&modeling::MESH_TOOLS));
                    self.model_sync(cx);
                } else {
                    self.sync(cx);
                }
            }
        }
        self.draw_outliner(cx, scope, walk)
    }
}

impl SceneEditorPaneRef {
    pub fn model_photo(&self, cx: &mut Cx, path: &std::path::Path) {
        if let Some(mut w) = self.borrow_mut() {
            if !w.loaded { w.initialize_layout(cx); }
            if let Err(e) = w.start_tabletop(cx, Some(path), tabletop::Mode::Review) {
                w.reject(cx, &e);
            }
        }
    }
    pub(super) fn map_photo(&self, cx: &mut Cx, path: &std::path::Path, name: &str, notes: &str) -> Result<(), String> {
        let mut w = self.borrow_mut().ok_or("无法打开场景编辑器，请重试。")?;
        if !w.loaded { w.initialize_layout(cx); }
        w.start_photo_map(cx, path, name, notes)
    }
    pub(super) fn finish_photo_map(&self, cx: &mut Cx) -> Option<(String, bool)> {
        self.borrow_mut()?.finish_photo_map(cx)
    }
    pub(super) fn photo_map_progress(&self) -> Option<(PhotoMapStage, std::time::Duration)> {
        let editor = self.borrow()?;
        let job = editor.photo_map_job.as_ref()?;
        Some((job.stage, job.started.elapsed()))
    }
    pub fn expanded(&self) -> bool {
        self.borrow().is_some_and(|w| w.expanded)
    }
    pub fn toggle_fullscreen(&self, cx: &mut Cx) -> bool {
        let Some(mut w) = self.borrow_mut() else {
            return false;
        };
        if w.review_active() || w.room_photo.is_some() {
            return false;
        }
        w.toggle_fullscreen(cx);
        true
    }
    pub fn take_open_request(&self) -> bool {
        self.borrow_mut()
            .map(|mut w| std::mem::take(&mut w.open_requested))
            .unwrap_or(false)
    }
    pub fn open_by_name(&self, cx: &mut Cx, name: &str) -> bool {
        let Some(mut w) = self.borrow_mut() else {
            return false;
        };
        w.open_requested = true;
        let _ = w.refresh(cx);
        let needle = name.trim();
        let target = w
            .saved
            .iter()
            .find(|s| s.id.eq_ignore_ascii_case(needle))
            .or_else(|| w.saved.iter().find(|s| s.name.eq_ignore_ascii_case(needle)))
            .cloned();
        if let Some(scene) = target {
            w.open(cx, scene);
            true
        } else {
            false
        }
    }
    pub fn task_scene(&self) -> Option<Revision> {
        let w = self.borrow()?;
        if w.model.is_some()
            || w.baseline != w.editor.scene
            || w.editor.scene.revision == 0
            || w.review_active()
        {
            return None;
        }
        w.editor.scene.reference()
    }

    /// Apply a canonical snapshot emitted by `dorobot_studio_core::studio_state::SceneStore`
    /// directly into the live 3D Makepad viewport, Outliner, and Object Properties (ADR 0003 D4).
    pub fn apply_store_export(
        &self,
        cx: &mut Cx,
        export: &dorobot_studio_core::studio_state::SceneUiExport,
    ) {
        let Some(mut w) = self.borrow_mut() else {
            return;
        };
        if w.model.is_some() {
            return;
        }
        if !w.loaded {
            w.loaded = true;
            w.expanded = false;
            w.applied_lang_rev = i18n::language_revision();
            w.show_shortcuts(cx);
        }
        w.pinned.extend(export.pinned.clone());
        w.catalog = export.catalog.clone();
        if w.editor.scene.id == export.scene.id {
            w.editor.change(export.scene.clone());
        } else {
            w.editor.open(export.scene.clone());
        }
        if export.scene.revision > 0 {
            w.baseline = export.scene.clone();
        }
        w.selected = export.selected_id.clone();
        w.candidate = export.candidate.clone();
        if !export.scene.instances.is_empty() {
            w.starter_dismissed = true;
        }
        let _ = w.refresh(cx);
        w.sync(cx);
        w.view.redraw(cx);
    }

    /// Snapshot the current live Makepad editor state so manual edits sync back into
    /// `SceneStore` and increment `state_rev` for optimistic CAS.
    pub fn snapshot_for_store(
        &self,
    ) -> Option<(Scene, HashMap<Revision, Asset>, Vec<Asset>, Option<String>)> {
        let w = self.borrow()?;
        if !w.loaded {
            return None;
        }
        Some((
            w.editor.scene.clone(),
            w.pinned.clone(),
            w.catalog.clone(),
            w.selected.clone(),
        ))
    }
}

const REG_HEADING_HANDLE_M: f64 = 0.42;

fn pick_registration_marker(
    camera: Camera,
    reg: &Registration,
    point: [f64; 2],
) -> Option<RegTarget> {
    let mut best_cam: Option<(String, f64)> = None;
    for (name, pose) in &reg.fixed_cameras {
        let world = [pose[0], pose[1], pose[2]];
        if camera.homogeneous(world)[3] < NEAR_W {
            continue;
        }
        let proj = camera.project(world);
        let dist = (point[0] - proj[0]).hypot(point[1] - proj[1]);
        if dist <= 12. && best_cam.as_ref().is_none_or(|(_, d)| dist < *d) {
            best_cam = Some((name.clone(), dist));
        }
    }
    if let Some((name, _)) = best_cam {
        return Some(RegTarget::FixedCamera(name));
    }
    let [rx, ry, yaw_deg] = reg.robot_xy_yaw;
    let yaw = yaw_deg.to_radians();
    let tip = [
        rx + REG_HEADING_HANDLE_M * yaw.cos(),
        ry + REG_HEADING_HANDLE_M * yaw.sin(),
        0.02,
    ];
    if camera.homogeneous(tip)[3] >= NEAR_W {
        let proj = camera.project(tip);
        if (point[0] - proj[0]).hypot(point[1] - proj[1]) <= 12. {
            return Some(RegTarget::RobotHeading);
        }
    }
    let base = [rx, ry, 0.02];
    if camera.homogeneous(base)[3] >= NEAR_W {
        let proj = camera.project(base);
        if (point[0] - proj[0]).hypot(point[1] - proj[1]) <= 16. {
            return Some(RegTarget::RobotStart);
        }
    }
    if let Some([fx, fy]) = camera.plane_hit(point[0], point[1], 0.0) {
        let rel = [fx - rx, fy - ry];
        let (sn, cs) = yaw.sin_cos();
        let local_x = cs * rel[0] + sn * rel[1];
        let local_y = cs * rel[1] - sn * rel[0];
        if local_x.abs() <= 0.31 && local_y.abs() <= 0.33 {
            return Some(RegTarget::RobotStart);
        }
    }
    None
}

fn clamp_robot_in_room(xy: [f64; 2], room: [f64; 2]) -> [f64; 2] {
    std::array::from_fn(|k| {
        let half = (room[k] * 0.5).max(0.02);
        let limit = (half - 0.05).max(half * 0.5).min(half - 1e-3);
        let rounded = (xy[k] * 100.).round() / 100.;
        rounded.clamp(-limit, limit)
    })
}

fn normalize_deg(deg: f64) -> f64 {
    let mut a = deg % 360.;
    if a > 180. {
        a -= 360.;
    } else if a <= -180. {
        a += 360.;
    }
    a.round()
}

#[allow(clippy::too_many_arguments)]
fn apply_registration_drag(
    camera: Camera,
    room: [f64; 2],
    grid: bool,
    target: &RegTarget,
    start: [f64; 2],
    point: [f64; 2],
    shift: bool,
    orig_robot: [f64; 3],
    orig_cam: Option<[f64; 6]>,
    reg: &mut Registration,
) -> Option<String> {
    let snap = |v: f64| {
        if grid {
            (v * 10.).round() / 10.
        } else {
            (v * 100.).round() / 100.
        }
    };
    match target {
        RegTarget::RobotStart if shift => {
            let yaw = normalize_deg(orig_robot[2] + (point[0] - start[0]) * 0.8);
            reg.robot_xy_yaw = [orig_robot[0], orig_robot[1], yaw];
            Some(format!(
                "Robot start · X {:.2} m · Y {:.2} m · {:.0}°",
                orig_robot[0], orig_robot[1], yaw
            ))
        }
        RegTarget::RobotStart => {
            let delta = camera.plane_delta([orig_robot[0], orig_robot[1], 0.], 2, start, point)?;
            let next = clamp_robot_in_room(
                [snap(orig_robot[0] + delta[0]), snap(orig_robot[1] + delta[1])],
                room,
            );
            reg.robot_xy_yaw = [next[0], next[1], orig_robot[2]];
            Some(format!(
                "Robot start · X {:.2} m · Y {:.2} m · {:.0}°",
                next[0], next[1], orig_robot[2]
            ))
        }
        RegTarget::RobotHeading => {
            let yaw = if let Some([fx, fy]) = camera.plane_hit(point[0], point[1], 0.) {
                let (dx, dy) = (fx - orig_robot[0], fy - orig_robot[1]);
                if dx.hypot(dy) > 0.02 {
                    normalize_deg(dy.atan2(dx).to_degrees())
                } else {
                    orig_robot[2]
                }
            } else {
                normalize_deg(orig_robot[2] + (point[0] - start[0]) * 0.8)
            };
            reg.robot_xy_yaw = [orig_robot[0], orig_robot[1], yaw];
            Some(format!(
                "Robot heading · {:.0}° (X {:.2} m, Y {:.2} m)",
                yaw, orig_robot[0], orig_robot[1]
            ))
        }
        RegTarget::FixedCamera(name) => {
            let mut pose = orig_cam?;
            if shift {
                let dz = camera.axis_distance_at([pose[0], pose[1], pose[2]], 2, start, point);
                pose[2] = snap((pose[2] + dz).max(0.05));
            } else {
                let delta = camera.plane_delta([pose[0], pose[1], pose[2]], 2, start, point)?;
                pose[0] = snap(pose[0] + delta[0]);
                pose[1] = snap(pose[1] + delta[1]);
            }
            reg.fixed_cameras.insert(name.clone(), pose);
            Some(format!(
                "Camera {name} · X {:.2} m · Y {:.2} m · Z {:.2} m",
                pose[0], pose[1], pose[2]
            ))
        }
    }
}

#[cfg(test)]
mod registration_gizmo_tests {
    use super::*;

    #[test]
    fn picks_robot_pad_heading_and_fixed_camera_markers() {
        let camera = Camera::new([4., 4.], true);
        let mut reg = Registration {
            robot_xy_yaw: [0.4, -0.2, 0.],
            ..Default::default()
        };
        reg.fixed_cameras
            .insert("overhead".into(), [-0.8, 0.9, 2.2, 0., 90., 0.]);

        let robot_px = camera.project([0.4, -0.2, 0.02]);
        assert_eq!(
            pick_registration_marker(camera, &reg, [robot_px[0], robot_px[1]]),
            Some(RegTarget::RobotStart)
        );

        let tip_px = camera.project([0.4 + REG_HEADING_HANDLE_M, -0.2, 0.02]);
        assert_eq!(
            pick_registration_marker(camera, &reg, [tip_px[0], tip_px[1]]),
            Some(RegTarget::RobotHeading)
        );

        let cam_px = camera.project([-0.8, 0.9, 2.2]);
        assert_eq!(
            pick_registration_marker(camera, &reg, [cam_px[0], cam_px[1]]),
            Some(RegTarget::FixedCamera("overhead".into()))
        );
    }

    #[test]
    fn clamps_dragged_robot_strictly_inside_room_walls() {
        let camera = Camera::new([3., 4.], true);
        let mut reg = Registration::default();
        let start = camera.project([0., 0., 0.]);
        let far = camera.project([10., -10., 0.]);
        apply_registration_drag(
            camera,
            [3., 4.],
            false,
            &RegTarget::RobotStart,
            [start[0], start[1]],
            [far[0], far[1]],
            false,
            [0., 0., 0.],
            None,
            &mut reg,
        );
        assert!(reg.check([3., 4.]).is_ok());
        assert!(reg.robot_xy_yaw[0] > 1.0 && reg.robot_xy_yaw[0] < 1.5);
        assert!(reg.robot_xy_yaw[1] < -1.5 && reg.robot_xy_yaw[1] > -2.0);
    }

    #[test]
    fn heading_handle_rotates_robot_yaw_and_camera_drag_moves_xy() {
        let camera = Camera::new([4., 4.], true);
        let mut reg = Registration::default();
        reg.fixed_cameras
            .insert("side".into(), [0.5, 0.5, 1.5, 0., 45., 0.]);

        let tip_start = camera.project([REG_HEADING_HANDLE_M, 0., 0.]);
        let north = camera.project([0., 0.8, 0.]);
        apply_registration_drag(
            camera,
            [4., 4.],
            false,
            &RegTarget::RobotHeading,
            [tip_start[0], tip_start[1]],
            [north[0], north[1]],
            false,
            [0., 0., 0.],
            None,
            &mut reg,
        );
        assert!((reg.robot_xy_yaw[2] - 90.).abs() <= 1.0);

        let cam_start = camera.project([0.5, 0.5, 1.5]);
        let cam_end = camera.project([1.1, -0.3, 1.5]);
        apply_registration_drag(
            camera,
            [4., 4.],
            false,
            &RegTarget::FixedCamera("side".into()),
            [cam_start[0], cam_start[1]],
            [cam_end[0], cam_end[1]],
            false,
            [0., 0., 0.],
            Some([0.5, 0.5, 1.5, 0., 45., 0.]),
            &mut reg,
        );
        let moved = reg.fixed_cameras["side"];
        assert!((moved[0] - 1.1).abs() <= 0.02);
        assert!((moved[1] + 0.3).abs() <= 0.02);
        assert!((moved[2] - 1.5).abs() <= 1e-6);
    }
}
