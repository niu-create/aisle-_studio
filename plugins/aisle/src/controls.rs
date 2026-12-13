//! Shared controls for the Studio project pages.
use dorobot_studio_plugin::*;

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    let AisleChoiceBase = DropDownFlat{
        height: 34
        padding: Inset{left: 11 right: 26 top: 4 bottom: 4}
        margin: 0.0
        popup_menu:PopupMenu{
            width:Fit{max:FitBound.Rel{base:Base.Full factor:0.94}}
            padding:4 draw_bg.border_radius:5.
            menu_item:PopupMenuItem{
                padding:Inset{left:16 right:14 top:5 bottom:5}
                draw_bg.border_radius:3.
            }
        }
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() {
                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 4.0)
                let idle = mix(#x2B2E35, #xFFFFFF, self.light)
                let dis = mix(#x23252A, #xF3F5F8, self.light)
                let hov = mix(#x333740, #xF2F5FA, self.light)
                let base = mix(idle, dis, self.disabled)
                let face = mix(base, hov, self.hover * (1.0 - self.disabled))
                let edge0 = mix(#x3E424B, #xD1D1D6, self.light)
                let accent = mix(#x0A84FF, #x007AFF, self.light)
                let edge = mix(edge0, accent, max(self.focus, self.active) * (1.0 - self.disabled))
                sdf.fill_keep(face)
                sdf.stroke(edge, 1.0)
                let x = self.rect_size.x - 13.0
                let y = self.rect_size.y * 0.5
                sdf.move_to(x - 3.5, y - 1.6)
                sdf.line_to(x, y + 1.8)
                sdf.line_to(x + 3.5, y - 1.6)
                let chev_idle = mix(#xB8BEC9, #x555D6A, self.light)
                let chev_dis = mix(#x6E7480, #xA0A6B0, self.light)
                sdf.stroke(mix(chev_idle, chev_dis, self.disabled), 1.3)
                return sdf.result
            }
        }
        draw_text +: {
            text_style: mod.widgets.ux.TEXT_BODY{}
        }
    }
    mod.widgets.AisleChoice = AisleChoiceBase{
        draw_bg +: { light: mod.widgets.ux.LIGHT }
    }
}
