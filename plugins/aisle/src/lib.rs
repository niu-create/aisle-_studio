use dorobot_studio_core::{
    api::{
        aisle::{
            Action, LiveCadenceBasis, LiveViewMode, Planner, RevisionSide, Robot, SimViewWindow,
            Workbench, WorkerAction, REFERENCE,
        },
        Backend, Intent,
    },
    data::robot_model::RobotModelLoader,
    ui::frame::{self, Themed},
    widgets::video_player::VideoPlayerWidgetRefExt,
};
use dorobot_studio_plugin::*;
use dorobot_studio_plugin::makepad_platform::file_dialogs::{FileDialog, FileDialogAction};
use dorobot_ux::kit::SparkWidgetRefExt;
use makepad_urdf_player::robot_view::RobotViewWidgetRefExt;
use std::path::PathBuf;
mod capabilities;
mod controls;
mod device_panel;
impl Panel {
    fn sync_grasp_mode(&self, cx: &mut Cx, w: &Workbench, visible: bool) {
        let control = self.root.button(cx, ids!(grasp_mode));
        self.root.widget(cx, ids!(grasp_mode)).set_visible(cx, visible && w.robot == Robot::Nano);
        control.set_enabled(cx, !w.busy());
        let chinese = dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese;
        control.set_text(cx, match (chinese, w.mobile_grasp) {
            (true, None) => "模式 · 关节测试", (true, Some(false)) => "模式 · 原地夹取", (true, Some(true)) => "模式 · 移动夹取",
            (false, None) => "Mode · controller", (false, Some(false)) => "Mode · stationary pick", (false, Some(true)) => "Mode · mobile pick",
        });
    }
}
fn fixed_grasp_summary(result: &serde_json::Value, lang: dorobot_studio_core::i18n::Language) -> String {
    if matches!(result["kind"].as_str(), Some("nano-room-mobile-pick" | "nano-room-stationary-pick")) {
        if let Some(err) = result["error"].as_str() { return err.to_owned(); }
        if result["task_mode"] == "dual_transfer" {
            let zh = lang == dorobot_studio_core::i18n::Language::Chinese;
            let overlap = result["dual_hold_s"].as_f64().unwrap_or_default();
            let contacts = result["unexpected_contacts"].as_array().map_or(0, Vec::len);
            let goal = match (zh, result["placement"] == "stack") {
                (true,true) => "叠放", (true,false) => "并排",
                (false,true) => "Stack", _ => "Side by side",
            };
            return if zh {
                format!("双臂仿真 · 左白右黑 · {goal} · 同时持物 {overlap:.2} 秒 · 意外接触 {contacts} 类")
            } else { format!("Left white / right black · {goal} · joint hold {overlap:.2}s · unexpected contacts {contacts}") };
        }
        if result["task_mode"] == "stack_transfer" {
            let mm = result["stack_offset_m"].as_f64().unwrap_or_default() * 1000.;
            let sec = result["stack_stable_s"].as_f64().unwrap_or_default();
            return if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("放置台 → 白块 → 黑块 · 中心偏差 {mm:.2} 毫米 · 松爪后稳定 {sec:.2} 秒")
            } else { format!("Platform → white → black · offset {mm:.2} mm · stable {sec:.2} s") };
        }
        if result["task_mode"] == "pair_transfer" {
            let mm = |i: usize| result["placements"][i]["error_m"].as_f64().unwrap_or_default()*1000.;
            return if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("依次搬运 · 白块 → 黑块 · 落点偏差 {:.1} / {:.1} 毫米 · 意外接触 {} 类", mm(0), mm(1), result["unexpected_contacts"].as_array().map_or(0, Vec::len))
            } else { format!("White → black · placement errors {:.1} / {:.1} mm", mm(0), mm(1)) };
        }
        let distance = result["route_length_m"].as_f64().unwrap_or_default();
        let lift = result["final_lift_m"].as_f64().unwrap_or_default() * 100.;
        let hold = result["final_hold_s"].as_f64().unwrap_or_default();
        let mobile = result["kind"] == "nano-room-mobile-pick";
        return if lang == dorobot_studio_core::i18n::Language::Chinese {
            let mode = if mobile { "移动夹取" } else { "原地夹取" };
            format!("右臂{mode} · 导航 {distance:.2} 米 · 抬升 {lift:.1} 厘米 · 保持 {hold:.2} 秒")
        } else { let mode = if mobile { "Mobile" } else { "Stationary" }; format!("{mode} right-arm pick · drove {distance:.2} m · lifted {lift:.1} cm · held {hold:.2} s") };
    }
    if result["kind"] != "nano-right-fixed-transfer" {
        let b = &result["binding"];
        let scene = b["scene"]["name"].as_str().unwrap_or("—");
        let rev = b["scene"]["revision"].as_u64().unwrap_or_default();
        let zh = lang == dorobot_studio_core::i18n::Language::Chinese;
        let lift = result["task_mode"] == "lift_hold";
        let title = match (zh, lift) {
            (true, true) => "右臂 · 夹起并保持",
            (false, true) => "Right arm · lift and hold",
            (true, false) => "右臂 · 场景抓放",
            (false, false) => "Right arm · scene grasp",
        };
        let title = if result["arm"] == "left" { title.replace("右臂", "左臂").replace("Right arm", "Left arm") } else { title.to_owned() };
        if let Some(reason) = result["error"].as_str() {
            return format!("{title} · {scene} v{rev}\n{reason}");
        }
        let checks = result["checks"].as_object().into_iter().flatten().filter(|(_,v)| v.as_bool()==Some(false)).map(|(k,_)|k.as_str()).collect::<Vec<_>>().join(", ");
        let detail = if result["task_success"] == true { "handoff.zip".to_owned() }
            else {format!("{} · {}", checks, result["contact_pairs"])};
        if lift {
            return format!("{title} · {scene} v{rev}\n{} {:.1} mm · {} {:.2} / 1.00 s\n{detail}",
                if zh {"物块中心抬高"} else {"Box centre lift"}, 1000.*result["final_lift_m"].as_f64().unwrap_or_default(),
                if zh {"末段双指保持"} else {"Final two-finger hold"}, result["final_hold_s"].as_f64().unwrap_or_default());
        }
        return format!("{title} · {scene} v{rev}\n{} {:.1} mm · {} {:.2} s\n{detail}",
            if zh {"落点误差"} else {"Placement error"},1000.*result["placement_error_m"].as_f64().unwrap_or_default(),
            if zh {"双指离台夹持"} else {"Unsupported hold"},result["max_continuous_hold_s"].as_f64().unwrap_or_default());
    }
    let held = result["max_continuous_hold_s"].as_f64().unwrap_or_default();
    let error_mm = 1000.0 * result["placement_error_m"].as_f64().unwrap_or_default();
    let passed = result["task_success"] == true;
    if lang == dorobot_studio_core::i18n::Language::Chinese {
        let next = if passed { "打开运行目录，分享 handoff.zip" } else { "打开运行目录，在 result.json 中查看未通过的判据" };
        format!("Nano 右臂 · 固定方块抓放 · MuJoCo\n双指夹持离台 {held:.2} 秒 · 落点误差 {error_mm:.1} 毫米\n{next}")
    } else {
        let next = if passed { "Open the run folder to share handoff.zip" } else { "Inspect failed checks in result.json" };
        format!("Nano right arm · fixed cube transfer · MuJoCo\nUnsupported two-finger lift {held:.2} s · placement error {error_mm:.1} mm\n{next}")
    }
}
mod evidence_panel;
mod evidence_history;
mod experiment;
mod joint_inspector;
pub mod octos_chat;
mod qualification;
pub mod replay_scrubber;
mod run_panel;
pub mod scene_editor;
mod skills;
mod survey;
pub mod task_binding;
pub mod trial_evidence;
mod workspace_panels;
use capabilities::{registered_worker_aliases, RobotCapabilities};
use replay_scrubber::{ReplayCursor, ReplayScrubberAction, ReplayScrubberWidgetRefExt};
use trial_evidence::TrialEvidenceWidgetRefExt;
use experiment::ExperimentPaneWidgetRefExt;
use scene_editor::SceneEditorPaneWidgetRefExt;
use task_binding::TaskBindingWidgetRefExt;

pub struct AislePlugin;
const PAGES: &[PanelDescriptor] = &[
    PanelDescriptor {
        id: "aisle_robot",
        title: "Robot",
        legacy_screen: None,
    },
    PanelDescriptor {
        id: "aisle_scene",
        title: "Scene",
        legacy_screen: None,
    },
    PanelDescriptor {
        id: "aisle_task",
        title: "Task",
        legacy_screen: None,
    },
    PanelDescriptor {
        id: "aisle_run",
        title: "Run",
        legacy_screen: None,
    },
    PanelDescriptor {
        id: "aisle_evidence",
        title: "Evidence",
        legacy_screen: None,
    },
    PanelDescriptor {
        id: "aisle_octos",
        title: "Octos",
        legacy_screen: None,
    },
];
impl StudioPlugin for AislePlugin {
    fn descriptor(&self) -> PluginDescriptor {
        PluginDescriptor {
            id: "dorobot.aisle",
            title: "AISLE Studio",
            api_version: API_VERSION,
            panels: PAGES,
        }
    }
    fn register(&self, vm: &mut ScriptVm) {
        controls::script_mod(vm);
        survey::script_mod(vm);
        scene_editor::gpu::script_mod(vm);
        scene_editor::script_mod(vm);
        task_binding::script_mod(vm);
        experiment::script_mod(vm);
        replay_scrubber::script_mod(vm);
        trial_evidence::script_mod(vm);
        script_mod(vm);
        octos_chat::script_mod(vm);
    }
    fn create(&self, panel: &str, vm: &mut ScriptVm) -> Result<Box<dyn PluginPanel>, String> {
        if panel == "aisle_octos" {
            return Ok(Box::new(octos_chat::OctosSkillPanel::new(vm)));
        }
        let value = match panel {
            "aisle_robot" => script_eval!(vm,{use mod.widgets.* AisleRobot{}}),
            "aisle_task" => script_eval!(vm,{use mod.widgets.* AisleTask{}}),
            "aisle_scene" => script_eval!(vm,{use mod.widgets.* AisleScene{}}),
            "aisle_run" => script_eval!(vm,{use mod.widgets.* AisleRun{}}),
            "aisle_evidence" => script_eval!(vm,{use mod.widgets.* AisleEvidence{}}),
            _ => return Err(format!("Unknown workbench page {panel}")),
        };
        Ok(Box::new(Panel {
            root: WidgetRef::script_from_value(vm, value),
            page: panel.into(),
            model: Default::default(),
            theme_rev: 0,
            frame: None,
            draft: None,
            room_preview: None,
            decision_preview: None,
            detailed_trial: None,
            joint_robot: None,
            joint_index: 0,
            survey_open: false,
            composer_open: panel == "aisle_scene",
            providers_checked: false,
            worker_aliases: Vec::new(),
            workers_loaded: false,
            run_history: evidence_history::History::default(),
            robot_mode: RobotMode::Model,
            experiment_open:false,
            trial_catalog_open:false,
            run_replay: ReplayCursor::default(),
            run_replay_key: None,
            ev_view_mode: EvidenceViewMode::Both,
            run_video_dir: None,
            run_video_frames: Vec::new(),
            run_video_shown: None,
            run_video_scan_at: None,
            live_labels_lang_rev: u64::MAX,
            skills:Default::default(),
            qualification:Default::default(),
        }))
    }
    fn reapply(&self, panel: &str, root: &mut WidgetRef, vm: &mut ScriptVm) {
        let value = match panel {
            "aisle_robot" => script_eval!(vm, { use mod.widgets.* AisleRobot{} }),
            "aisle_task" => script_eval!(vm, { use mod.widgets.* AisleTask{} }),
            "aisle_scene" => script_eval!(vm, { use mod.widgets.* AisleScene{} }),
            "aisle_run" => script_eval!(vm, { use mod.widgets.* AisleRun{} }),
            "aisle_evidence" => script_eval!(vm, { use mod.widgets.* AisleEvidence{} }),
            "aisle_octos" => script_eval!(vm, { use mod.widgets.* AisleOctos{} }),
            _ => return,
        };
        root.script_apply(vm, &Apply::ScriptReapply, &mut Scope::empty(), value);
    }
    fn can_disable(&self, b: &dyn Backend) -> Result<(), String> {
        if b.aisle().is_some_and(|w| w.busy()) {
            Err("Stop the active AISLE job first".into())
        } else {
            Ok(())
        }
    }
}
script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    let Title=Label{width:Fill text:"" draw_text +:{text_style:mod.widgets.ux.TEXT_H1{}}}
    let Section=Label{width:Fill text:"" draw_text +:{text_style:mod.widgets.ux.TEXT_META{}}}
    let Body=Label{width:Fill max_lines:12 text:""}
    let Card=mod.widgets.ux.Card{padding:16.0 spacing:10.0 flow:Down draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}}
    let Bar=View{width:Fill height:Fit flow:Right spacing:8.0 align:Align{y:0.5}}
    let Page=View{width:Fill height:Fill flow:Down padding:0 spacing:0}
    let PageBody=View{width:Fill height:Fill flow:Down padding:Inset{left:16 right:16 top:12 bottom:12} spacing:10.0}
    let FormTitle=Label{width:Fill draw_text +:{text_style:mod.widgets.ux.TEXT_TITLE{}}}
    let InlineHeading=Label{
        width:Fill max_lines:1 text_overflow:Ellipsis
        align:Align{x:1.0 y:0.5} margin:Inset{left:8 right:4}
        draw_text +:{
            light:instance(0.0)
            text_style:mod.widgets.ux.FONT_REGULAR{font_size:10.5}
            get_color:fn(){return mix(#x6E7482,#x868D99,self.light)}
        }
    }
    let SubPrimary=mod.widgets.ux.PrimaryButton{
        height:44 min_height:44 padding:Inset{left:14 right:14 top:0 bottom:0}
        draw_bg +:{
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,6.0,self.rect_size.x-1.0,self.rect_size.y-12.0,4.0)
                let base=mix(#x0A84FF,#x007AFF,self.light)
                let press=mix(#x0066CC,#x0055B8,self.light)
                let fill=mix(mix(base,press,self.hover*0.35),press,self.down)
                sdf.fill_keep(mix(fill,mix(#x2A2D34,#xD1D1D6,self.light),self.disabled))
                sdf.stroke(mix(#x64B5FF,#x0055CC,self.light),self.focus*1.4)
                return sdf.result
            }
        }
    }
    let SubTool=mod.widgets.ux.ToolButton{
        height:44 min_height:44 padding:Inset{left:12 right:12 top:0 bottom:0}
        draw_bg +:{
            on:instance(0.0)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,6.0,self.rect_size.x-1.0,self.rect_size.y-12.0,4.0)
                let base=mix(#x2B2E35,#xFFFFFF,self.light)
                let hov=mix(#x19334D,#xE5F0FF,self.light)
                let dn=mix(#x234263,#xD5E5F9,self.light)
                let active=mix(#x19334D,#xDCEBFF,self.light)
                let idle=mix(mix(base,hov,self.hover),active,self.on)
                let fill=mix(idle,dn,self.down)
                let edge0=mix(mix(#x3E424B,#xD1D1D6,self.light),mix(#x0A84FF,#x007AFF,self.light),self.on)
                let edge=mix(edge0,mix(#x0A84FF,#x007AFF,self.light),self.focus)
                sdf.fill_keep(mix(fill,mix(#x23252A,#xECEEF2,self.light),self.disabled))
                sdf.stroke(edge,1.0)
                return sdf.result
            }
        }
        draw_text +:{
            on:instance(0.0)
            get_color:fn(){
                let idle=mix(#xE5E7EC,#x232933,self.light)
                let active=mix(#x64B5FF,#x0066CC,self.light)
                let c=mix(idle,active,self.on)
                return mix(c,mix(#x7E8490,#x636366,self.light),self.disabled)
            }
        }
    }
    let FormButton=mod.widgets.ux.ToolButton{
        height:44 draw_text +:{text_style:mod.widgets.ux.TEXT_NAV{}}
    }
    let ModeBar=View{width:Fit height:44 flow:Right spacing:4 align:Align{y:0.5}}
    let Mode=FormButton{width:Fit height:44 padding:Inset{left:12 right:12}
        draw_text +:{get_color:fn(){
            let idle=mix(#xAEB5C2,#x4B525E,self.light)
            let active=mix(#x0A84FF,#x007AFF,self.light)
            return mix(idle,active,self.on)
        }}
        draw_bg +:{pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,6.0,self.rect_size.x-1.0,self.rect_size.y-12.0,6.0)
            let hov=mix(#x2B2E35,#xE9EFF7,self.light)
            let act=mix(#x19334D,#xDCEBFF,self.light)
            let dn=mix(#x234263,#xD0E3FA,self.light)
            let clear=vec4(hov.xyz,0.0)
            let idle=mix(mix(clear,hov,self.hover),act,self.on)
            sdf.fill_keep(mix(idle,dn,self.down))
            let acc=mix(#x0A84FF,#x007AFF,self.light)
            sdf.stroke(mix(vec4(acc.xyz,0.0),acc,self.focus*(1.0-self.on)),1.0)
            return sdf.result
        }}}
    let ReadyRow=View{
        width:Fill height:Fit flow:Right align:Align{y:0.5} spacing:10
        padding:Inset{left:13 right:13 top:10 bottom:10}
        show_bg:true
        draw_bg +:{
            light:instance(0.0)
            tone:instance(1.0)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,7.0)
                if self.tone > 1.5 {
                    sdf.fill_keep(mix(#x182C42,#xE7F1FF,self.light))
                    sdf.stroke(mix(#x2A5B8E,#x8DBBF8,self.light),1.0)
                } else {
                    sdf.fill_keep(mix(#x2B2E35,#xEEF1F6,self.light))
                    sdf.stroke(mix(#x286640,#x8CD2A3,self.light),1.0)
                }
                return sdf.result
            }
        }
    }
    let FkBox=View{
        width:Fill height:Fit flow:Down spacing:5
        padding:Inset{left:10 right:10 top:8 bottom:8}
        show_bg:true
        draw_bg +:{
            light:instance(0.0)
            near_limit:instance(0.0)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,6.0)
                let bg0=mix(#x2B2E35,#xEEF1F6,self.light)
                let ed0=mix(#x30343D,#xD9DDE5,self.light)
                let bg_w=mix(#x362814,#xFEF3E0,self.light)
                let ed_w=mix(#xB87314,#xD98B1E,self.light)
                sdf.fill_keep(mix(bg0,bg_w,self.near_limit))
                sdf.stroke(mix(ed0,ed_w,self.near_limit),1.0)
                return sdf.result
            }
        }
    }
    let SwitchRow=FormButton{
        width:Fill align:Align{x:0.0 y:0.5} padding:Inset{left:12 right:68}
        draw_bg +:{pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
            let base=mix(#x2B2E35,#xF4F5F8,self.light)
            let hov=mix(#x333740,#xEDF0F5,self.light)
            let edge0=mix(#x3E424B,#x00000000,self.light)
            let focus_c=mix(#x0A84FF,#x007AFF,self.light)
            sdf.fill_keep(mix(base,hov,self.hover))
            sdf.stroke(mix(edge0,focus_c,self.focus),1.2)
            let sx=self.rect_size.x-53.0
            sdf.box(sx,10.0,42.0,24.0,12.0)
            let track_off=mix(#x4C515C,#x939AA5,self.light)
            let track_on=mix(#x30D158,#x13774B,self.light)
            sdf.fill(mix(track_off,track_on,self.on))
            sdf.circle(sx+12.0+18.0*self.on,22.0,9.5)
            sdf.fill(#xFFFFFF)
            return sdf.result
        }}
        draw_text +:{get_color:fn(){return mix(#xF5F5F7,#x28303D,self.light)}}
    }
    let PreviewRobot=RobotView{
        width:Fill height:Fill keyboard_controls:false
        sky_zenith:#(if frame::light_mode() > 0.5 { vec4(0.882, 0.910, 0.949, 1.0) } else { vec4(0.102, 0.114, 0.141, 1.0) })
        sky_horizon:#(if frame::light_mode() > 0.5 { vec4(0.961, 0.969, 0.980, 1.0) } else { vec4(0.153, 0.173, 0.212, 1.0) })
        ground_color:#(if frame::light_mode() > 0.5 { vec4(0.898, 0.914, 0.937, 1.0) } else { vec4(0.125, 0.137, 0.169, 1.0) })
        ground2_color:#(if frame::light_mode() > 0.5 { vec4(0.898, 0.914, 0.937, 1.0) } else { vec4(0.125, 0.137, 0.169, 1.0) })
        grid_color:#(if frame::light_mode() > 0.5 { vec4(0.624, 0.667, 0.741, 1.0) } else { vec4(0.243, 0.271, 0.325, 1.0) })
    }
    let InstructionInputBase=TextInput{
        width:Fill height:108 is_multiline:true
        padding:12 draw_text.text_style.font_size:14
        draw_bg +:{
            light:instance(0.0)
            pixel:fn(){
                let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                sdf.box(1.0,1.0,self.rect_size.x-2.0,self.rect_size.y-2.0,6.0)
                let fill=mix(#x1A1C21,#xF9FAFC,self.light)
                let edge0=mix(#x3A3E48,#xC7CCD4,self.light)
                let accent=mix(#x0A84FF,#x007AFF,self.light)
                sdf.fill_keep(fill) sdf.stroke(mix(edge0,accent,self.focus),1.3)
                return sdf.result
            }
        }
    }
    let SubHeaderBar=View{
        width:Fill height:44 flow:Right spacing:8.0 align:Align{y:0.5}
        padding:Inset{left:16 right:16 top:0 bottom:0}
        show_bg:true
        draw_bg +:{
            light:instance(0.0)
            pixel:fn(){
                let base=mix(#x18191D,#xF2F2F7,self.light)
                let edge=mix(#x272A31,#xDFE2E8,self.light)
                let t=step(self.rect_size.y-1.0,self.pos.y*self.rect_size.y)
                return mix(base,edge,t)
            }
        }
    }
    mod.widgets.AisleTask=Page{
        sub_bar := SubHeaderBar{draw_bg +:{light:mod.widgets.ux.LIGHT}
            ModeBar{select_scene := Mode{text:"Scene binding"} task_controller := Mode{text:"Controller"} skill_mode := Mode{text:"Skill library"}}
            grasp_mode := SubTool{text:"Stationary pick"}
            task_heading := InlineHeading{text:"Robot task"}
            next_run := SubPrimary{visible:true text:"Open Run"}
        }
        context_label := Section{visible:false}
        PageBody{
        binding_banner := Card{visible:false width:Fill height:Fit flow:Right align:Align{y:0.5} padding:Inset{left:14 right:14 top:9 bottom:9} spacing:10
            binding_status := Body{width:Fill max_lines:2}
            edit_binding_btn := mod.widgets.ux.ToolButton{height:30 min_height:30 text:"Edit binding…"}
        }
        binding_stale := mod.widgets.ux.Card{visible:false width:Fill height:Fit padding:10 spacing:4 flow:Down draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:8.0}
            Label{width:Fill max_lines:2 text:"Scene binding changed — prepare a matching controller before opening Run." draw_text +:{color:#(if frame::light_mode() > 0.5 { vec4(0.600, 0.388, 0.0, 1.0) } else { vec4(1.0, 0.702, 0.251, 1.0) }) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:12}}}
        }
        skill_panel := View{visible:false width:Fill height:Fit flow:Down spacing:4
            Bar{skill_sources := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}} skill_use := mod.widgets.ux.ToolButton{text:"Use selected skill"} skill_clear := mod.widgets.ux.ToolButton{text:"Use direct AISLE"} skill_refresh := mod.widgets.ux.ToolButton{text:"Refresh"}}
            skill_contract := Body{max_lines:2} skill_status := Body{max_lines:2}}
        skill_applied := Body{visible:false max_lines:1}
        project_task := TaskBinding{visible:false}
        row := View{width:Fill height:Fill flow:Right spacing:12.0
            editor := Card{width:394 height:Fill padding:0
                form_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:18 spacing:12
                    FormTitle{text:"Task instruction" margin:Inset{top:4}}
                    instruction := InstructionInputBase{
                        draw_bg +:{light:mod.widgets.ux.LIGHT}
                        empty_text:"Describe the robot task"}
                    onboard := SwitchRow{text:"Onboard RGB off"}
                    task_video_bar := Bar{
                        task_record_toggle := SwitchRow{width:Fill text:"Video trace · On"}
                        task_video_fps_btn := FormButton{width:Fit height:44 text:"20 fps"}
                    }
                    task_file_bar := Bar{
                        task_open_file_btn := mod.widgets.ux.ToolButton{width:Fill text:"Open task…"}
                        task_save_file_btn := mod.widgets.ux.ToolButton{width:Fill text:"Save task as…"}
                    }
                    task_file_note := Body{visible:false max_lines:4}
                    author_hint := Section{visible:false text:""}
                    codex := FormButton{width:Fill height:44 text:"Ask Codex"
                        draw_bg +:{promote:instance(1.0) pixel:fn(){
                            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                            let base=mix(#x2B2E35,#xFFFFFF,self.light)
                            let hov=mix(#x19334D,#xE5F0FF,self.light)
                            let dn=mix(#x234263,#xD5E5F9,self.light)
                            let normal=mix(mix(base,hov,self.hover*0.5),dn,self.down)
                            let accent_base=mix(#x0A84FF,#x007AFF,self.light)
                            let accent_press=mix(#x0066CC,#x0055B8,self.light)
                            let accent=mix(mix(accent_base,accent_press,self.hover*0.35),accent_press,self.down)
                            let fill=mix(normal,accent,self.promote)
                            sdf.fill_keep(mix(fill,mix(#x25272D,#xE5E5EA,self.light),self.disabled))
                            let edge0=mix(#x3E424B,#xD1D1D6,self.light)
                            sdf.stroke(mix(mix(edge0,accent_base,self.promote),mix(#x64B5FF,#x0060CC,self.light),self.focus),1.0)
                            return sdf.result
                        }}
                        draw_text +:{promote:instance(1.0) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:14} get_color:fn(){
                            let idle=mix(mix(#xE5E7EC,#x232933,self.light),#xFFFFFF,self.promote)
                            return mix(idle,mix(#x7E8490,#x636366,self.light),self.disabled)
                        }}
                    }
                    reference := FormButton{width:Fill height:44 text:"Generate baseline"
                        draw_bg +:{promote:instance(0.0) pixel:fn(){
                            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                            sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                            let base=mix(#x2B2E35,#xFFFFFF,self.light)
                            let hov=mix(#x19334D,#xE5F0FF,self.light)
                            let dn=mix(#x234263,#xD5E5F9,self.light)
                            let normal=mix(mix(base,hov,self.hover*0.5),dn,self.down)
                            let accent_base=mix(#x0A84FF,#x007AFF,self.light)
                            let accent_press=mix(#x0066CC,#x0055B8,self.light)
                            let accent=mix(mix(accent_base,accent_press,self.hover*0.35),accent_press,self.down)
                            let fill=mix(normal,accent,self.promote)
                            sdf.fill_keep(mix(fill,mix(#x25272D,#xE5E5EA,self.light),self.disabled))
                            let edge0=mix(#x3E424B,#xD1D1D6,self.light)
                            sdf.stroke(mix(mix(edge0,accent_base,self.promote),mix(#x64B5FF,#x0060CC,self.light),self.focus),1.0)
                            return sdf.result
                        }}
                        draw_text +:{promote:instance(0.0) get_color:fn(){
                            let idle=mix(mix(#xE5E7EC,#x232933,self.light),#xFFFFFF,self.promote)
                            return mix(idle,mix(#x7E8490,#x636366,self.light),self.disabled)
                        }}
                    }
                    controller_section := View{width:Fill height:Fit flow:Down spacing:8
                        FormTitle{text:"Prepared controller"}
                        detail := Body{max_lines:0}
                        revision_history := Bar{older := FormButton{width:Fill text:"Earlier revision"} newer := FormButton{width:Fill text:"Later revision"}}
                        revision_actions := Bar{revise_codex := mod.widgets.ux.ToolButton{width:Fill text:"Revise · Codex"}}
                    }
                }
            }
            model_card := Card{width:Fill height:Fill Bar{preview_title := FormTitle{} review_controller := FormButton{text:"Review changes"}}
                author_inputs := Body{max_lines:2}
                diff_scroll := ScrollYView{width:Fill height:Fill flow:Down controller_changes := Body{max_lines:0}}
                model_loading := Body{visible:false}
                robot := PreviewRobot{} onboard_photo := VideoPlayer{width:Fill height:Fill}}
        }
        status := Body{visible:false}
        }
    }
    mod.widgets.AisleRobot=Page{
        sub_bar := SubHeaderBar{draw_bg +:{light:mod.widgets.ux.LIGHT}
            ModeBar{robot_mode := Mode{text:"Model"} joint_mode := Mode{text:"Joint limits"} cameras_mode := Mode{text:"Cameras"} hardware_mode := Mode{text:"Hardware"}}
            robot_heading := InlineHeading{text:"Robot setup"}
            next_scene := SubPrimary{text:"Open Scene"}
        }
        context_label := Section{visible:false}
        PageBody{
        row := View{width:Fill height:Fill flow:Right spacing:12
            model_card := Card{width:Fill height:Fill
                Bar{
                    FormTitle{width:Fill max_lines:1 text_overflow:Ellipsis text:"URDF 3D Preview"}
                    Section{width:Fit max_lines:1 text:"Drag to orbit · Scroll to zoom"}
                }
                model_loading := Body{visible:false}
                robot := PreviewRobot{tint_selected_links:true}
            }
            inspector := Card{width:340 height:Fill padding:0
                fixture_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:16 spacing:10
                    FormTitle{text:"Robot setup"}
                    robot_choice := AisleChoice{width:Fill height:44 draw_text +:{max_lines:1 text_overflow:Ellipsis} labels:["Adora Nano · Dual-Arm (17 DOF)" "Unitree G1 · Humanoid (29 DOF)"]}
                    fixture_controls := View{width:Fill height:Fit flow:Down spacing:8
                        Section{text:"Kinematics summary"}
                        detail := Body{}
                        Bar{
                            urdf_ok_chip := mod.widgets.ux.MockupChip{draw_bg +:{tone:1.0} chip_text +:{text:"✓ URDF verified" draw_text +:{tone:1.0}}}
                            inspect := FormButton{height:34 text:"Inspect model"}
                        }
                    }
                    joint_card := View{visible:false width:Fill height:Fit flow:Down spacing:10
                        Bar{
                            FormTitle{width:Fill text:"Interactive FK Joint Sliders"}
                            urdf_fk_chip := mod.widgets.ux.MockupChip{draw_bg +:{tone:4.0} chip_text +:{text:"URDF" draw_text +:{tone:4.0}}}
                        }
                        joint_query := TextInput{width:Fill height:36 empty_text:"Filter by joint name"}
                        joint_count := Body{}
                        Bar{joint_previous := mod.widgets.ux.ToolButton{text:"Previous"} joint_next := mod.widgets.ux.ToolButton{text:"Next"}}
                        fk_box := FkBox{
                            Bar{
                                joint_name := Section{width:Fill}
                                joint_pose_val := Label{width:Fit max_lines:1 text:"" draw_text +:{light:instance(0.0) text_style:mod.widgets.ux.FONT_MEDIUM{font_size:11.0} get_color:fn(){return mix(#x32D5C8,#x0F9D92,self.light)}}}
                            }
                            joint_slider := Slider{
                                width:Fill height:28 min:0 max:1 default:0.5
                                text_input +:{visible:false}
                                draw_bg +:{
                                    color:#(if frame::light_mode() > 0.5 { vec4(0.847, 0.882, 0.922, 1.0) } else { vec4(0.204, 0.220, 0.259, 1.0) })
                                    color_hover:#(if frame::light_mode() > 0.5 { vec4(0.800, 0.847, 0.902, 1.0) } else { vec4(0.247, 0.267, 0.314, 1.0) })
                                    color_focus:#(if frame::light_mode() > 0.5 { vec4(0.800, 0.847, 0.902, 1.0) } else { vec4(0.247, 0.267, 0.314, 1.0) })
                                    color_drag:#(if frame::light_mode() > 0.5 { vec4(0.761, 0.820, 0.886, 1.0) } else { vec4(0.278, 0.302, 0.357, 1.0) })
                                    val_color:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.039, 0.518, 1.0, 1.0) })
                                    val_color_hover:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.400, 0.850, 1.0) } else { vec4(0.250, 0.620, 1.0, 1.0) })
                                    val_color_focus:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.039, 0.518, 1.0, 1.0) })
                                    val_color_drag:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.400, 0.850, 1.0) } else { vec4(0.250, 0.620, 1.0, 1.0) })
                                    handle_color:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.392, 0.710, 1.0, 1.0) })
                                    handle_color_hover:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.360, 0.800, 1.0) } else { vec4(0.550, 0.800, 1.0, 1.0) })
                                    handle_color_focus:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.392, 0.710, 1.0, 1.0) })
                                    handle_color_drag:#(if frame::light_mode() > 0.5 { vec4(0.0, 0.360, 0.800, 1.0) } else { vec4(0.550, 0.800, 1.0, 1.0) })
                                    border_color:#(if frame::light_mode() > 0.5 { vec4(0.796, 0.835, 0.882, 1.0) } else { vec4(0.243, 0.259, 0.294, 1.0) })
                                    border_color_2:#(if frame::light_mode() > 0.5 { vec4(0.796, 0.835, 0.882, 1.0) } else { vec4(0.243, 0.259, 0.294, 1.0) })
                                }
                            }
                            Bar{
                                joint_bounds_lo := Section{width:Fill text:""}
                                joint_bounds_hi := Section{width:Fit text:""}
                            }
                        }
                        joint_reset := mod.widgets.ux.ToolButton{width:Fill height:34 text:"↺ Reset pose"}
                        joint_detail := Body{max_lines:0}
                    }
                    calibration := View{visible:false width:Fill height:Fit flow:Down spacing:10
                        FormTitle{text:"Onboard Camera Mounts"} calibration_detail := Body{max_lines:0}
                        Bar{calibration_path := TextInput{width:Fill height:44 empty_text:"Camera survey JSON"} browse_calibration := mod.widgets.ux.ToolButton{height:44 text:"Browse…"}}
                        import_calibration := FormButton{text:"Import camera survey"}
                        clear_calibration := FormButton{text:"Clear robot override"}
                    }
                }
            }
        }
        device := Card{width:Fill height:Fill
            device_title := Title{}
            device_info := Body{}
            device_endpoint := TextInput{width:Fill height:34 empty_text:"Network interface and DDS domain, e.g. en0@0"}
            Bar{device_replay := mod.widgets.ux.PrimaryButton{text:"Replay through DDS"} device_listen := mod.widgets.ux.ToolButton{text:"Observe device"} device_stop := mod.widgets.ux.StopButton{text:"Stop"}}
            run_preflight_trial := FormButton{text:"Open Run"}
            device_result := Body{}
            device_folder := mod.widgets.ux.ToolButton{text:"Open preflight folder"}
        }
        status := Body{visible:false}
        }
    }
    mod.widgets.AisleScene=Page{
        scene_modes := SubHeaderBar{draw_bg +:{light:mod.widgets.ux.LIGHT}
            ModeBar{composer_mode := Mode{text:"Layout"} asset_mode := Mode{text:"Photos & assets"} conditions_mode := Mode{text:"Physics"}}
            scene_heading := InlineHeading{text:"Scene editor"}
            next_task := SubTool{text:"Open Task"}
            create_bound_task := SubPrimary{visible:false text:"Create task"}
        }
        context_label := Section{visible:false}
        project_survey := SurveyPane{visible:false padding:Inset{left:16 right:16 top:10 bottom:10}}
        composer := SceneEditorPane{visible:false}
        row := View{width:Fill height:Fill flow:Right spacing:12.0 padding:Inset{left:16 right:16 top:12 bottom:12}
            inspector := Card{width:Fill height:Fill padding:0.0
                fixture_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:16.0 spacing:12.0
                FormTitle{text:"Simulation conditions"}
                fixture_kind := Body{}
                physics_fixture_bar := Bar{
                    standard := SubTool{text:"Standard"}
                    compliant := SubTool{text:"Compliant"}
                }
                fixture := Body{max_lines:16}
                room_env_section := View{visible:false width:Fill height:Fit flow:Down spacing:6.0
                    Section{text:"Room environment"}
                    Bar{Section{width:140 text:"Ambient R G B (0–1)"} room_ambient := TextInput{width:Fill height:34 empty_text:"Use scene default"}}
                    Bar{Section{width:140 text:"Floor friction (0–2)"} room_friction := TextInput{width:Fill height:34 empty_text:"Use scene default"}}
                    save_environment := mod.widgets.ux.ToolButton{text:"Save environment"}
                }
                }
            }
        }
        status := Body{visible:false}
    }
    mod.widgets.AisleRun=Page{
        sub_bar := SubHeaderBar{draw_bg +:{light:mod.widgets.ux.LIGHT}
            ModeBar{local_run := Mode{text:"Simulation"} experiment_mode := Mode{text:"Experiments"}}
            run_heading := InlineHeading{text:"Live simulation"}
            entrance_demo := mod.widgets.ux.PrimaryButton{text:"Entry pick demo"}
            grasp_mode := SubTool{text:"Stationary pick"}
            scene_left_grasp := SubTool{text:"Left arm · scene grasp"}
            scene_right_grasp := SubTool{text:"Run scene grasp"}
            fixed_right_grasp := SubTool{text:"Right-arm fixed workcell"}
            workers := SubTool{text:"Remote worker"}
        }
        context_label := Section{visible:false}
        PageBody{
        experiment_pane := ExperimentPane{visible:false}
        normal_run := View{width:Fill height:Fill flow:Down spacing:10
                    grasp_bar := Bar{
                        grasp_video := mod.widgets.ux.ToolButton{width:Fit height:32 min_height:32 text:"Grasp 3D · All"}
                        dual_demo := mod.widgets.ux.ToolButton{width:Fit height:32 min_height:32 text:"Dual arms + Skill"}
                        pair_demo := mod.widgets.ux.ToolButton{width:Fit height:32 min_height:32 text:"White → black"}
                    }
        empty_run := Card{visible:false width:Fill height:Fit spacing:10 padding:18
            FormTitle{text:"Pre-Flight Readiness Checklist"}
            ready_row_robot := ReadyRow{
                ready_robot := Body{width:Fill max_lines:2}
                review_robot_empty := mod.widgets.ux.ToolButton{height:34 min_height:34 text:"Review"}
            }
            ready_row_scene := ReadyRow{
                ready_scene := Body{width:Fill max_lines:2}
                review_scene_empty := mod.widgets.ux.ToolButton{height:34 min_height:34 text:"Edit"}
            }
            ready_row_task := ReadyRow{
                draw_bg +:{tone:2.0}
                ready_task := Body{width:Fill max_lines:2}
                prepare_run := mod.widgets.ux.PrimaryButton{height:44 min_height:44 text:"Open Task"}
            }
        }
        readiness := Bar{check_robot := FormButton{text:"Review robot"} check_scene := FormButton{text:"Review scene"}}
        row := View{width:Fill height:Fill flow:Right spacing:12.0
            viewport := Card{width:Fill height:Fill spacing:8
                live_view_bar := Bar{
                    camera_label := Section{width:Fill max_lines:1 text_overflow:Ellipsis}
                    live_mode_choice := AisleChoice{width:138 height:30 draw_text +:{max_lines:1 text_overflow:Ellipsis}
                        labels:["Live view" "Sneak view" "Headless (Off)"]}
                    live_window_choice := AisleChoice{width:132 height:30 draw_text +:{max_lines:1 text_overflow:Ellipsis}
                        labels:["Operator 3/4" "Top-down" "Side profile" "Robot head"]}
                    sneak_btn := mod.widgets.ux.ToolButton{height:30 min_height:30 text:"Sneak peek"}
                }
                live_off_hint := Body{visible:false max_lines:3 text:""}
                camera := VideoPlayer{width:Fill height:Fill}
            }
            fleet_controls := Card{width:310 height:Fill padding:0
                fleet_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:12 spacing:6
                    Section{text:"Registered worker"}
                    worker_choice := AisleChoice{width:Fill}
                    Section{text:"Worker connection"}
                    node := TextInput{width:Fill height:34 empty_text:"local or configured SSH worker"}
                    Bar{connect := mod.widgets.ux.ToolButton{text:"Connect"} refresh := mod.widgets.ux.ToolButton{text:"Refresh"}}
                    capacity := Body{}
                    Bar{clock := mod.widgets.ux.ToolButton{text:"Sim time"} period := mod.widgets.ux.ToolButton{text:"RGB / 1 s"}}
                    Bar{queue_stream := mod.widgets.ux.PrimaryButton{text:"Stream run"} queue_background := mod.widgets.ux.ToolButton{text:"Background run"}}
                    Section{text:"Selected job"} job_detail := Body{}
                    Bar{older_job := mod.widgets.ux.ToolButton{text:"Previous"} newer_job := mod.widgets.ux.ToolButton{text:"Next"} sample_job := mod.widgets.ux.ToolButton{text:"Snapshot"}}
                    Bar{cancel_job := mod.widgets.ux.StopButton{text:"Cancel job"} fetch_job := mod.widgets.ux.ToolButton{text:"Fetch evidence"}}
                }
            }
            inspector := Card{width:308 height:Fill padding:0
                run_inspector_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:14 spacing:8
                    measure_label := Section{}
                    detail := Body{max_lines:14}
                    Section{text:"Live view cadence"}
                    Bar{
                        live_cadence_basis := mod.widgets.ux.ToolButton{width:Fill height:32 min_height:32 text:"By FPS"}
                        live_cadence_rate := mod.widgets.ux.ToolButton{width:Fit height:32 min_height:32 text:"20 fps"}
                    }
                    Section{text:"Evidence video trace"}
                    Bar{
                        run_record_video := mod.widgets.ux.ToolButton{width:Fill height:32 min_height:32 text:"Video trace · On"}
                        run_record_fps := mod.widgets.ux.ToolButton{width:Fit height:32 min_height:32 text:"20 fps"}
                    }
                    Bar{start_run := mod.widgets.ux.ToolButton{text:"Start run"
                    draw_bg +:{promote:instance(1.0) pixel:fn(){
                        let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                        sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                        let base=mix(#x2B2E35,#xFFFFFF,self.light)
                        let hov=mix(#x19334D,#xE5F0FF,self.light)
                        let dn=mix(#x234263,#xD5E5F9,self.light)
                        let normal=mix(mix(base,hov,self.hover*0.5),dn,self.down)
                        let accent_base=mix(#x0A84FF,#x007AFF,self.light)
                        let accent_press=mix(#x0066CC,#x0055B8,self.light)
                        let accent=mix(mix(accent_base,accent_press,self.hover*0.35),accent_press,self.down)
                        let fill=mix(normal,accent,self.promote)
                        sdf.fill_keep(mix(fill,mix(#x25272D,#xE5E5EA,self.light),self.disabled))
                        let edge0=mix(#x3E424B,#xD1D1D6,self.light)
                        sdf.stroke(mix(mix(edge0,accent_base,self.promote),mix(#x64B5FF,#x0060CC,self.light),self.focus),1.0)
                        return sdf.result
                    }}
                    draw_text +:{promote:instance(1.0) get_color:fn(){
                        let idle=mix(mix(#xE5E7EC,#x232933,self.light),#xFFFFFF,self.promote)
                        return mix(idle,mix(#x7E8490,#x636366,self.light),self.disabled)
                    }}
                } stop_run := mod.widgets.ux.StopButton{text:"Stop"}}
                    open_evidence := mod.widgets.ux.PrimaryButton{visible:false width:Fill text:"Open Evidence →"}
                }
            }
        }
        status := Body{visible:false}
    }
        }
    }
    mod.widgets.AisleEvidence=Page{
        sub_bar := SubHeaderBar{draw_bg +:{light:mod.widgets.ux.LIGHT}
            ModeBar{trial_mode := Mode{text:"Run evidence"} ev_mode := Mode{text:"Experiment trials"}
                evaluation_mode := Mode{text:"Batch evaluation"} qa_mode := Mode{text:"Skill qualification"}}
            ev_heading := InlineHeading{text:"Run evidence"}
            device_mode := SubTool{text:"Preflight results"}
        }
        PageBody{
        qa_panel := ScrollYView{width:Fill height:Fill flow:Down spacing:10 visible:false
            qa_cohort_card := Card{width:Fill height:Fit spacing:7
                Bar{Title{width:Fill text:"Registered simulation cohort"} qa_refresh := mod.widgets.ux.ToolButton{text:"Refresh"}}
                qa_scope := Body{}
                Bar{Section{width:100 text:"Registration"} qa_selector := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis} labels:["No registrations"]}}
                qa_identity := Body{}
                Bar{qa_register := mod.widgets.ux.ToolButton{text:"Register current controller"} qa_run := mod.widgets.ux.PrimaryButton{text:"Run remaining cases"} qa_verify := mod.widgets.ux.ToolButton{text:"Verify measurements"}}
            }
            qa_review_card := Card{width:Fill height:Fit spacing:7
                Bar{qa_result := Title{width:Fill} qa_inspect := mod.widgets.ux.ToolButton{text:"Inspect case evidence" visible:false}}
                qa_inspector := View{width:Fill height:Fit flow:Down spacing:5 visible:false
                    qa_case_picker := Bar{Section{width:55 text:"Case"} qa_case_selector := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis} labels:["Choose a case"]}}
                    qa_case_coverage := Body{}
                    qa_case_summary := Body{max_lines:12}
                    qa_exposures := Bar{visible:false
                        qa_previous_exposure := mod.widgets.ux.ToolButton{text:"Previous exposure"}
                        qa_exposure_count := Section{width:Fill}
                        qa_next_exposure := mod.widgets.ux.ToolButton{text:"Next exposure"}
                    }
                    qa_exposure_caption := Body{}
                    qa_exposure_rgb := VideoPlayer{width:Fill height:160 visible:false}
                }
                qa_failure_scroll := ScrollYView{width:Fill height:72 flow:Down qa_failures := Body{max_lines:180}}
                qa_development := View{width:Fill height:Fit flow:Down spacing:3 visible:false
                    Bar{qa_cases := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis} labels:["Choose failed layout"]} qa_replay_case := mod.widgets.ux.ToolButton{text:"Test current controller on layout"}}
                    qa_comparison := Body{visible:false}
                    qa_inspect_retry := mod.widgets.ux.ToolButton{text:"Inspect retry observations" visible:false}
                }
                Section{text:"Reviewer decision"} qa_decision := Body{}
                Bar{Section{width:100 text:"Reviewer"} qa_reviewer := TextInput{width:Fill height:36 empty_text:"Trusted signer identity"} Section{width:62 text:"Reason"} qa_reason := TextInput{width:Fill height:36 empty_text:"Reason for this decision"}}
                Bar{qa_approve := mod.widgets.ux.ToolButton{text:"Approve simulation"} qa_reject := mod.widgets.ux.ToolButton{text:"Reject simulation"} qa_export := mod.widgets.ux.ToolButton{text:"Export signed handoff"}}
                qa_status := Body{}
            }
        }
        ev_catalog := TrialEvidence{visible:false}
        standard_evidence := View{width:Fill height:Fill flow:Down spacing:6
        history_bar := Bar{visible:false
            task_filter_label := Section{width:Fit text:"Task"}
            task_filter := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
            range_filter_label := Section{width:Fit text:"Range"}
            range_filter := AisleChoice{width:126}
            trial_selector := AisleChoice{width:185 draw_text +:{max_lines:1 text_overflow:Ellipsis}}
        }
        context_label := Section{visible:false}
        room_actions := Bar{room_baseline := mod.widgets.ux.ToolButton{text:"Use as room baseline"} room_details := mod.widgets.ux.ToolButton{text:"Trial details"}}
        device := Card{width:Fill height:Fill
            device_title := Title{}
            device_info := Body{}
            device_endpoint := TextInput{width:Fill height:34 empty_text:"Network interface and DDS domain, e.g. en0@0"}
            Bar{device_replay := mod.widgets.ux.PrimaryButton{text:"Replay through DDS"} device_listen := mod.widgets.ux.ToolButton{text:"Observe device"} device_stop := mod.widgets.ux.StopButton{text:"Stop"}}
            device_result := Body{}
            device_folder := mod.widgets.ux.ToolButton{text:"Open preflight folder"}
        }
        cohort := Card{width:Fill height:Fill
            Bar{Section{width:90 text:"Evaluation"} archive_path := TextInput{width:Fill height:36 empty_text:"Candidate batch folder or its batch.json"} browse_archive := mod.widgets.ux.ToolButton{height:36 text:"Browse…"}}
            Bar{Section{width:90 text:"Baseline"} baseline_path := TextInput{width:Fill height:36 empty_text:"Optional baseline batch folder or its batch.json"} browse_baseline := mod.widgets.ux.ToolButton{height:36 text:"Browse…"}}
            Bar{verify_archive := mod.widgets.ux.PrimaryButton{text:"Verify evaluation"} compare_archives := mod.widgets.ux.ToolButton{text:"Compare with baseline"}}
            cohort_verdict := Title{} cohort_detail := Body{}
            failure_bar := Bar{earlier_failure := mod.widgets.ux.ToolButton{text:"Previous failure"} later_failure := mod.widgets.ux.ToolButton{text:"Next failure"}}
            ScrollYView{width:Fill height:Fill flow:Down failure_detail := Body{max_lines:64}}
        }
        summary := Card{width:Fill height:Fit summary_title := Section{text:"Task outcome"} verdict := Title{} detail := Body{}
            Bar{prepare_evidence := mod.widgets.ux.PrimaryButton{visible:false height:44 text:"Open Task"}}}
        plot := Card{width:Fill height:Fill spacing:8
            ev_view_bar := Bar{
                ev_view_both := mod.widgets.ux.ToolButton{height:30 min_height:30 text:"Video + Curve"}
                ev_view_video := mod.widgets.ux.ToolButton{height:30 min_height:30 text:"Video trace"}
                ev_view_curve := mod.widgets.ux.ToolButton{height:30 min_height:30 text:"Curve"}
                ev_video_status := Section{width:Fill max_lines:1 text_overflow:Ellipsis text:""}
            }
            ev_media_row := View{width:Fill height:Fill flow:Right spacing:10
                ev_video_box := View{width:Fill height:Fill flow:Down spacing:4
                    ev_video_label := Section{text:"Recorded video trace"}
                    ev_video := VideoPlayer{width:Fill height:Fill}
                }
                ev_curve_box := View{width:Fill height:Fill flow:Down spacing:4
                    trace_label := Section{}
                    trace := Spark{width:Fill height:Fill}
                    Bar{scale_start := Section{width:Fill text:""} scale_end := Section{width:Fit text:""}}
                }
            }
            run_scrubber := ReplayScrubber{visible:false}}
        decision_card := Card{width:Fill height:Fill
            decision_title := Title{}
            Body{text:"Camera order from left to right · Head, left wrist, right wrist"}
            prev_label := Section{} prev_rgb := VideoPlayer{width:Fill height:Fill}
            curr_label := Section{} curr_rgb := VideoPlayer{width:Fill height:Fill}
        }
        change_bar := Bar{
            decision_rgb := mod.widgets.ux.ToolButton{text:"Inspect decision RGB"}
            previous_change := mod.widgets.ux.ToolButton{text:"Previous revision"}
            current_change := mod.widgets.ux.ToolButton{text:"Current revision"}
        }
        skill_bar := Bar{visible:false
            generate_skill := mod.widgets.ux.PrimaryButton{text:"Generate Skill"}
            choose_skill_data := mod.widgets.ux.ToolButton{visible:false text:"Choose data…"}
            open_skill := mod.widgets.ux.ToolButton{visible:false text:"Open Skill folder"}
            skill_note := Body{width:Fill max_lines:2}
        }
        trial_bar := Bar{previous := mod.widgets.ux.ToolButton{text:"Previous run"} next := mod.widgets.ux.ToolButton{text:"Next run"}
            diagnose_ev := mod.widgets.ux.ToolButton{text:"✦ Diagnose & Fix"
                draw_bg +:{promote:instance(0.0) pixel:fn(){
                    let sdf=Sdf2d.viewport(self.pos*self.rect_size)
                    sdf.box(0.5,0.5,self.rect_size.x-1.0,self.rect_size.y-1.0,4.0)
                    let base=mix(#x2B2E35,#xFFFFFF,self.light)
                    let hov=mix(#x19334D,#xE5F0FF,self.light)
                    let dn=mix(#x234263,#xD5E5F9,self.light)
                    let normal=mix(mix(base,hov,self.hover*0.5),dn,self.down)
                    let accent_base=mix(#x0A84FF,#x007AFF,self.light)
                    let accent_press=mix(#x0066CC,#x0055B8,self.light)
                    let accent=mix(mix(accent_base,accent_press,self.hover*0.35),accent_press,self.down)
                    let fill=mix(normal,accent,self.promote)
                    sdf.fill_keep(mix(fill,mix(#x25272D,#xE5E5EA,self.light),self.disabled))
                    let edge0=mix(#x3E424B,#xD1D1D6,self.light)
                    sdf.stroke(mix(mix(edge0,accent_base,self.promote),mix(#x64B5FF,#x0060CC,self.light),self.focus),1.0)
                    return sdf.result
                }}
                draw_text +:{promote:instance(0.0) get_color:fn(){
                    let idle=mix(mix(#xE5E7EC,#x232933,self.light),#xFFFFFF,self.promote)
                    return mix(idle,mix(#x7E8490,#x636366,self.light),self.disabled)
                }}
            }
            folder := mod.widgets.ux.ToolButton{text:"Open run folder"}
            export := mod.widgets.ux.PrimaryButton{text:"Export episode"} replay := mod.widgets.ux.PrimaryButton{text:"Open in Replay"}}
        status := Body{visible:false}
        }
        }
    }
}
#[derive(Clone, Copy, PartialEq)]
enum RobotMode { Model, Joints, Cameras, Hardware }

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum EvidenceViewMode {
    Both,
    Video,
    Curve,
}

struct Panel {
    root: WidgetRef,
    page: String,
    model: RobotModelLoader,
    theme_rev: u64,
    frame: Option<(PathBuf, u64)>,
    draft: Option<(Robot, Option<PathBuf>)>,
    room_preview: Option<PathBuf>,
    decision_preview: Option<PathBuf>,
    detailed_trial: Option<PathBuf>,
    joint_robot: Option<Robot>,
    joint_index: usize,
    robot_mode: RobotMode,
    survey_open: bool,
    composer_open: bool,
    providers_checked: bool,
    worker_aliases: Vec<String>,
    workers_loaded: bool,
    run_history: evidence_history::History,
    experiment_open:bool,
    trial_catalog_open:bool,
    run_replay: ReplayCursor,
    run_replay_key: Option<(Option<PathBuf>, usize)>,
    ev_view_mode: EvidenceViewMode,
    run_video_dir: Option<PathBuf>,
    run_video_frames: Vec<PathBuf>,
    run_video_shown: Option<(PathBuf, usize)>,
    run_video_scan_at: Option<std::time::Instant>,
    live_labels_lang_rev: u64,
    skills:skills::Skills,
    qualification:qualification::Qualification,
}
fn has_cli(name: &str) -> bool {
    let Some(paths) = std::env::var_os("PATH") else { return false };
    std::env::split_paths(&paths).any(|dir| {
        let candidate = dir.join(name);
        candidate.is_file()
    })
}

const DIALOG_CALIBRATION: LiveId = live_id!(aisle_pick_calibration);
const DIALOG_ARCHIVE: LiveId = live_id!(aisle_pick_archive);
const DIALOG_BASELINE: LiveId = live_id!(aisle_pick_baseline);
const DIALOG_TASK_OPEN: LiveId = live_id!(aisle_task_ctrl_open);
const DIALOG_TASK_SAVE_AS: LiveId = live_id!(aisle_task_ctrl_save_as);

impl Panel {
    fn label(&self, cx: &mut Cx, id: &[LiveId], s: &str) {
        self.root.label(cx, id).set_text(cx, s);
    }
    /// What the last "Open task…" / "Save task as…" on the Controller view did, shown under those
    /// buttons (English source; the shell localizes it from the catalog). Empty hides the line:
    /// a dialog was just opened, so a cancelled one leaves nothing behind.
    fn task_file_note(&self, cx: &mut Cx, s: &str) {
        self.label(cx, ids!(task_file_note), s);
        self.root.widget(cx, ids!(task_file_note)).set_visible(cx, !s.is_empty());
    }
    fn show_camera(&mut self, cx: &mut Cx, dir: Option<&PathBuf>, buffered: bool) {
        use std::io::Read;
        let camera = self.root.video_player(cx, ids!(camera));
        if self.frame.as_ref().is_some_and(|(old, _)| Some(old) != dir) {
            camera.clear(cx);
            self.frame = None;
        }
        let Some(dir) = dir else { return };
        let last = self.frame.as_ref().map(|(_, tick)| *tick);
        if buffered && last.is_some() && camera.borrow().is_some_and(|v| v.measured_frame_pending()) {
            return;
        }
        let open = |name: &str, recent: bool| {
            let mut file = std::fs::File::open(dir.join(name)).ok()?;
            let mut stamp = [0; 4];
            file.read_exact(&mut stamp).ok()?;
            let tick = u32::from_be_bytes(stamp) as u64;
            if last.is_some_and(|previous| tick <= previous) {
                return None;
            }
            if recent && file.metadata().ok()?.modified().ok()?.elapsed().ok()? > std::time::Duration::from_millis(80) {
                return None;
            }
            Some((tick, file))
        };
        let next = if buffered && last.is_some() {
            open("preview-previous.rgb", true)
        } else {
            None
        };
        let Some((tick, mut file)) = next.or_else(|| open("preview.rgb", false)) else { return };
        // The producer atomically replaces this file. Its header and pixels belong to the same exposure.
        let Ok(meta) = file.metadata() else { return };
        const SMALL: u64 = 4 + 480 * 320 * 3;
        const LARGE: u64 = 4 + 480 * 360 * 3;
        const HD: u64 = 4 + 640 * 400 * 3;
        const ROOM: u64 = 4 + 1152 * 432 * 3;
        let (width, height) = match meta.len() {
            SMALL => (480, 320),
            LARGE => (480, 360),
            HD => (640, 400),
            ROOM => (1152, 432),
            _ => return,
        };
        let mut rgb = vec![0; width * height * 3];
        if file.read_exact(&mut rgb).is_ok() {
            if let Some(mut view) = camera.borrow_mut() {
                view.set_measured_frame(cx, (width, height), &rgb, tick, dir);
                self.frame = Some((dir.clone(), tick));
            }
        }
    }
    fn camera_title(&self, cx: &mut Cx, title: &str, streaming: bool) {
        if streaming {
            let cadence = self.root.video_player(cx, ids!(camera)).live_cadence();
            self.label(cx, ids!(camera_label), &format!("{title} · {cadence}"));
        } else {
            self.label(cx, ids!(camera_label), title);
        }
    }
    fn model(&mut self, cx: &mut Cx, w: &Workbench) {
        let p = w.robot.model();
        let viewer = self.root.robot_view(cx, ids!(robot));
        if self
            .model
            .request(Some((p.clone(), p.parent().unwrap().into())))
        {
            viewer.clear_robot(cx);
            self.label(cx, ids!(model_loading), "Loading robot model…");
            self.root.widget(cx, ids!(model_loading)).set_visible(cx, true);
        }
        if let Some(result) = self.model.take_ready() {
            match result {
                Ok(robot) => {
                    self.root.widget(cx, ids!(model_loading)).set_visible(cx, false);
                    if let Some(mut v) = viewer.borrow_mut() {
                        v.set_robot(cx, robot);
                        if matches!(self.page.as_str(), "aisle_task" | "aisle_robot")
                            && RobotCapabilities::for_robot(w.robot).supports_onboard_rgb
                        {
                            let distance = v.view_distance() * 0.77;
                            v.set_view_distance(cx, distance);
                        }
                    }
                }
                Err(error) => self.label(cx, ids!(model_loading), &error),
            }
        }
    }
}
impl PluginPanel for Panel {
    fn root(&self) -> WidgetRef {
        self.root.clone()
    }
    fn sync(&mut self, cx: &mut Cx, context: &PanelContext<'_>) {
        let Some(w) = context.backend.aisle() else {
            self.label(
                cx,
                ids!(status),
                "Open a local Studio workspace to run AISLE",
            );
            return;
        };
        let light = frame::light_mode();
        let theme_rev = frame::theme_revision();
        if self.theme_rev != theme_rev {
            frame::apply_light(
                cx,
                &self.root,
                &[
                    (ids!(editor), Themed::Bg),
                    (ids!(binding_banner), Themed::Bg),
                    (ids!(edit_binding_btn), Themed::Both),
                    (ids!(binding_stale), Themed::Bg),
                    (ids!(instruction), Themed::Bg),
                    (ids!(robot_choice), Themed::Bg),
                    (ids!(task_filter), Themed::Bg),
                    (ids!(range_filter), Themed::Bg),
                    (ids!(trial_selector), Themed::Bg),
                    (ids!(urdf_ok_chip), Themed::Bg),
                    (ids!(urdf_ok_chip.chip_text), Themed::Text),
                    (ids!(urdf_fk_chip), Themed::Bg),
                    (ids!(urdf_fk_chip.chip_text), Themed::Text),
                    (ids!(fk_box), Themed::Bg),
                    (ids!(joint_pose_val), Themed::Text),
                    (ids!(joint_reset), Themed::Both),
                    (ids!(ready_row_robot), Themed::Bg),
                    (ids!(ready_row_scene), Themed::Bg),
                    (ids!(ready_row_task), Themed::Bg),
                    (ids!(review_robot_empty), Themed::Both),
                    (ids!(review_scene_empty), Themed::Both),
                    (ids!(diagnose_ev), Themed::Both),
                    (ids!(open_evidence), Themed::Both),
                    (ids!(standard), Themed::Both),
                    (ids!(compliant), Themed::Both),
                    (ids!(sub_bar), Themed::Bg),
                    (ids!(scene_modes), Themed::Bg),
                    (ids!(robot_heading), Themed::Text),
                    (ids!(scene_heading), Themed::Text),
                    (ids!(task_heading), Themed::Text),
                    (ids!(run_heading), Themed::Text),
                    (ids!(ev_heading), Themed::Text),
                    (ids!(next_scene), Themed::Both),
                    (ids!(next_run), Themed::Both),
                    (ids!(next_task), Themed::Both),
                    (ids!(create_bound_task), Themed::Both),
                    (ids!(workers), Themed::Both),
                    (ids!(device_mode), Themed::Both),
                    (ids!(reference), Themed::Both),
                    (ids!(codex), Themed::Both),
                    (ids!(onboard), Themed::Both),
                    (ids!(task_record_toggle), Themed::Both),
                    (ids!(task_video_fps_btn), Themed::Both),
                    (ids!(task_open_file_btn), Themed::Both),
                    (ids!(task_save_file_btn), Themed::Both),
                    (ids!(live_mode_choice), Themed::Bg),
                    (ids!(live_window_choice), Themed::Bg),
                    (ids!(sneak_btn), Themed::Both),
                    (ids!(live_cadence_basis), Themed::Both),
                    (ids!(live_cadence_rate), Themed::Both),
                    (ids!(run_record_video), Themed::Both),
                    (ids!(run_record_fps), Themed::Both),
                    (ids!(ev_view_both), Themed::Both),
                    (ids!(ev_view_video), Themed::Both),
                    (ids!(ev_view_curve), Themed::Both),
                    (ids!(inspector), Themed::Bg),
                    (ids!(model_card), Themed::Bg),
                    (ids!(viewport), Themed::Bg),
                    (ids!(empty_run), Themed::Bg),
                    (ids!(fleet_controls), Themed::Bg),
                    (ids!(cohort), Themed::Bg),
                    (ids!(device), Themed::Bg),
                    (ids!(qa_cohort_card), Themed::Bg),
                    (ids!(qa_review_card), Themed::Bg),
                    (ids!(qa_register), Themed::Both),
                    (ids!(qa_run), Themed::Both),
                    (ids!(qa_verify), Themed::Both),
                    (ids!(qa_replay_case), Themed::Both),
                    (ids!(qa_approve), Themed::Both),
                    (ids!(qa_reject), Themed::Both),
                    (ids!(qa_export), Themed::Both),
                    (ids!(qa_refresh), Themed::Both),
                    (ids!(qa_mode), Themed::Both),
                    (ids!(ev_mode), Themed::Both),
                    (ids!(decision_card), Themed::Bg),
                    (ids!(joint_card), Themed::Bg),
                    (ids!(standard_evidence.summary), Themed::Bg),
                    (ids!(plot), Themed::Bg),
                ],
                light,
            );
            self.providers_checked = false;
            self.theme_rev = theme_rev;
        }
        if self.page=="aisle_evidence" {
            let standard = !self.trial_catalog_open && !self.qualification.open;
            for (id, selected) in [
                (ids!(trial_mode) as &[LiveId], standard && !w.show_evaluation && !w.show_device),
                (ids!(evaluation_mode), standard && w.show_evaluation),
                (ids!(device_mode), standard && w.show_device),
                (ids!(ev_mode), self.trial_catalog_open),
                (ids!(qa_mode), self.qualification.open),
            ] {
                frame::sync_nav_button(cx, &self.root.widget(cx, id), selected, light);
            }
            for id in [ids!(trial_mode) as &[LiveId], ids!(evaluation_mode), ids!(device_mode)] {
                self.root.button(cx, id).set_enabled(cx, !w.busy());
            }
            self.root.widget(cx,ids!(qa_panel)).set_visible(cx,self.qualification.open);
            self.root.widget(cx,ids!(standard_evidence)).set_visible(cx,!self.trial_catalog_open && !self.qualification.open);
            self.root.widget(cx,ids!(ev_catalog)).set_visible(cx,self.trial_catalog_open);
            self.label(cx,ids!(ev_heading),if self.trial_catalog_open {"Experiment trials"} else if w.show_evaluation {"Batch evaluation"} else if w.show_device {"Preflight results"} else {"Run evidence"});
            if self.qualification.open {
                self.label(cx,ids!(ev_heading),"Skill qualification");
                self.qualification_sync(cx,w);
                return;
            }
            if self.trial_catalog_open {self.root.trial_evidence(cx,ids!(ev_catalog)).update(cx,w);return;}
        }
        let kind = match self.page.as_str() {
            "aisle_evidence" => &w.evidence["kind"],
            "aisle_run" if !w.progress.is_null() => &w.progress["kind"],
            _ => &w.plan["kind"],
        };
        let standing = kind == "standing-inspection";
        let transfer = kind == "table-transfer";
        let mobile = transfer || kind == "visual-approach";
        self.label(
            cx,
            ids!(context_label),
            &format!(
                "{}   ·   {}",
                if self.page == "aisle_evidence" {
                    w.evidence["robot"].as_str().unwrap_or("Run history")
                } else {
                    w.robot.name()
                },
                "Nexus simulation"
            ),
        );
        let hide_stale_status = w.status == "Ready"
            || (!w.busy()
                && w.error.is_none()
                && w.status.ends_with(" · scene"));
        self.label(cx, ids!(status), if hide_stale_status { "" } else { &w.status });
        let robot_caps = RobotCapabilities::for_robot(w.robot);
        match self.page.as_str() {
            "aisle_task" => self.sync_task(cx, w, robot_caps, light, transfer, mobile),
            "aisle_robot" => self.sync_robot(cx, w, robot_caps, light, standing, transfer, mobile),
            "aisle_scene" => self.sync_scene(cx, w, robot_caps, light, standing, transfer, mobile),
            "aisle_run" => self.run(cx, w),
            _ => self.sync_evidence(cx, w, robot_caps, light, standing, transfer, mobile),
        }
    }
    fn handle_actions(&mut self, cx: &mut Cx, actions: &Actions, b: &mut dyn Backend) -> bool {
        if self.page == "aisle_task" {
            if let Some((record_video, video_fps)) = self
                .root
                .task_binding(cx, ids!(project_task))
                .take_video_sync()
            {
                b.dispatch(Intent::Aisle(Action::SetRecordVideo(record_video)));
                b.dispatch(Intent::Aisle(Action::SetRecordVideoFps(video_fps)));
            }
        }
        for action in actions {
            match action.downcast_ref::<FileDialogAction>() {
                Some(FileDialogAction::FileSelected { id, paths }) => {
                    let Some(path) = paths.first() else { continue };
                    let text = path.to_string_lossy().into_owned();
                    if *id == DIALOG_CALIBRATION && self.page == "aisle_robot" {
                        self.root.text_input(cx, ids!(calibration_path)).set_text(cx, &text);
                        b.dispatch(Intent::Aisle(Action::ImportCalibration(path.clone())));
                        return true;
                    } else if *id == DIALOG_ARCHIVE && self.page == "aisle_evidence" {
                        self.root.text_input(cx, ids!(archive_path)).set_text(cx, &text);
                        return true;
                    } else if *id == DIALOG_BASELINE && self.page == "aisle_evidence" {
                        self.root.text_input(cx, ids!(baseline_path)).set_text(cx, &text);
                        return true;
                    } else if *id == DIALOG_TASK_OPEN && self.page == "aisle_task" {
                        let store = dorobot_studio_core::survey::Survey::new(
                            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
                        );
                        match store.import_task_file(path) {
                            Ok(imported) => {
                                self.root
                                    .text_input(cx, ids!(instruction))
                                    .set_text(cx, &imported.instruction);
                                b.dispatch(Intent::Aisle(Action::SetRecordVideo(
                                    imported.record_video,
                                )));
                                b.dispatch(Intent::Aisle(Action::SetRecordVideoFps(
                                    imported.video_fps,
                                )));
                                // The opened task does not become the one in the Scene-binding
                                // form, so that form must not take these settings as its own.
                                if let Some((on, fps)) =
                                    b.aisle().map(|w| (w.record_video, w.record_video_fps))
                                {
                                    self.root
                                        .task_binding(cx, ids!(project_task))
                                        .acknowledge_video_trace(on, fps);
                                }
                                self.task_file_note(
                                    cx,
                                    &format!("Opened task '{}' from {}", imported.name, path.display()),
                                );
                            }
                            Err(e) => self.task_file_note(cx, &format!("{e:#}")),
                        }
                        return true;
                    }
                }
                Some(FileDialogAction::SaveFileSelected { id, path })
                    if *id == DIALOG_TASK_SAVE_AS && self.page == "aisle_task" =>
                {
                    let store = dorobot_studio_core::survey::Survey::new(
                        dorobot_studio_core::runtime::user_data().join("aisle/survey"),
                    );
                    let instruction = self
                        .root
                        .text_input(cx, ids!(instruction))
                        .text()
                        .trim()
                        .to_owned();
                    let instruction = if instruction.is_empty() {
                        REFERENCE.to_owned()
                    } else {
                        instruction
                    };
                    let (robot_name, record_video, video_fps) = b
                        .aisle()
                        .map(|w| (w.robot.name().to_owned(), w.record_video, w.record_video_fps))
                        .unwrap_or_else(|| ("Nano".into(), true, 20));
                    let mut draft = dorobot_studio_core::survey::task::SavedTask {
                        name: dorobot_studio_core::survey::task::task_name_from_path(path),
                        robot: robot_name,
                        instruction,
                        record_video,
                        video_fps,
                        ..Default::default()
                    };
                    if let Ok(existing) = store.saved_tasks() {
                        if existing
                            .iter()
                            .any(|t| t.name.eq_ignore_ascii_case(&draft.name))
                        {
                            draft.name = store.unique_task_name(&draft.name);
                        }
                    }
                    match store
                        .save_task_doc(&draft, false)
                        .and_then(|saved| {
                            store.export_task_file(&saved, path)?;
                            Ok(saved)
                        }) {
                        Ok(saved) => {
                            self.task_file_note(
                                cx,
                                &format!("Saved task '{}' to {}", saved.name, path.display()),
                            );
                        }
                        Err(e) => self.task_file_note(cx, &format!("{e:#}")),
                    }
                    return true;
                }
                _ => {}
            }
        }
        if self.page == "aisle_task" {
            if self
                .root
                .button(cx, ids!(task_open_file_btn))
                .clicked(actions)
            {
                self.task_file_note(cx, "");
                cx.open_select_file_dialog(
                    FileDialog::new()
                        .set_id(DIALOG_TASK_OPEN)
                        .set_title("Open task file".into())
                        .add_filter("AISLE Task".into(), vec!["json".into()]),
                );
                return true;
            }
            if self
                .root
                .button(cx, ids!(task_save_file_btn))
                .clicked(actions)
            {
                self.task_file_note(cx, "");
                cx.open_save_file_dialog(
                    FileDialog::new()
                        .set_id(DIALOG_TASK_SAVE_AS)
                        .set_title("Save task as".into())
                        .set_filename("robot-task.task.json".into())
                        .add_filter("AISLE Task".into(), vec!["json".into()]),
                );
                return true;
            }
            if self
                .root
                .button(cx, ids!(task_record_toggle))
                .clicked(actions)
            {
                let next = b.aisle().is_some_and(|w| !w.record_video);
                b.dispatch(Intent::Aisle(Action::SetRecordVideo(next)));
                return true;
            }
            if self
                .root
                .button(cx, ids!(task_video_fps_btn))
                .clicked(actions)
            {
                b.dispatch(Intent::Aisle(Action::CycleRecordVideoFps));
                return true;
            }
        }
        if self.page == "aisle_robot" && self.root.button(cx, ids!(browse_calibration)).clicked(actions) {
            cx.open_select_file_dialog(
                FileDialog::new()
                    .set_id(DIALOG_CALIBRATION)
                    .set_title("Choose camera survey JSON".into())
                    .add_filter("Camera survey".into(), vec!["json".into(), "zip".into()]),
            );
            return true;
        }
        if self.page == "aisle_evidence" {
            for (btn, dialog, title) in [
                (ids!(browse_archive) as &[LiveId], DIALOG_ARCHIVE, "Choose candidate evaluation archive"),
                (ids!(browse_baseline), DIALOG_BASELINE, "Choose baseline evaluation archive"),
            ] {
                if self.root.button(cx, btn).clicked(actions) {
                    // Offer what Verify can read: the local evaluation reads a batch through its
                    // batch.json; only the Python worker reads ZIP archives.
                    let (kind, extension) = if std::env::var_os("DOROBOT_USE_PYTHON_WORKER").is_some() {
                        ("Evaluation ZIP", "zip")
                    } else {
                        ("Experiment batch (batch.json)", "json")
                    };
                    cx.open_select_file_dialog(
                        FileDialog::new()
                            .set_id(dialog)
                            .set_title(title.into())
                            .add_filter(kind.into(), vec![extension.into()]),
                    );
                    return true;
                }
            }
        }
        if self.page=="aisle_task" && b.aisle().is_some_and(|w|self.skill_actions(cx,actions,w)){return true;}
        if self.page=="aisle_evidence" && b.aisle().is_some_and(|w|self.qualification_actions(cx,actions,w)){return true;}
        if self.page == "aisle_evidence" {
            let trials = self.root.button(cx, ids!(ev_mode)).clicked(actions);
            if trials {
                self.qualification.open = false;
                self.trial_catalog_open = true;
                return true;
            }
            if [ids!(trial_mode) as &[LiveId], ids!(evaluation_mode), ids!(device_mode)].iter()
                .any(|id| self.root.button(cx, id).clicked(actions)) {
                self.qualification.open = false;
                self.trial_catalog_open = false;
            }
        }
        if self.page == "aisle_run" {
            if self.root.button(cx, ids!(experiment_mode)).clicked(actions) {
                self.experiment_open = true;
                self.root.redraw(cx);
                return true;
            }
            if self.root.button(cx, ids!(local_run)).clicked(actions) {
                self.experiment_open = false;
                self.root.redraw(cx);
            }
            if self.root.button(cx, ids!(workers)).clicked(actions) {
                self.experiment_open = false;
                let open = b.aisle().is_some_and(|w| !w.workers_open);
                b.dispatch(Intent::Aisle(Action::Workers(open)));
                self.root.redraw(cx);
                return true;
            }
            if let Some(idx) = self.root.drop_down(cx, ids!(worker_choice)).selected(actions) {
                if let Some(alias) = self.worker_aliases.get(idx).cloned() {
                    self.root.text_input(cx, ids!(node)).set_text(cx, &alias);
                    b.dispatch(Intent::Aisle(Action::ConnectWorker(alias)));
                    return true;
                }
            }
            if let Some(idx) = self.root.drop_down(cx, ids!(live_mode_choice)).selected(actions) {
                let mode = match idx {
                    0 => LiveViewMode::Live,
                    1 => LiveViewMode::Sneak,
                    _ => LiveViewMode::Off,
                };
                b.dispatch(Intent::Aisle(Action::SetLiveViewMode(mode)));
                return true;
            }
            if let Some(idx) = self.root.drop_down(cx, ids!(live_window_choice)).selected(actions) {
                let win = SimViewWindow::from_u8(idx as u8);
                b.dispatch(Intent::Aisle(Action::SetLiveViewWindow(win)));
                return true;
            }
            if self.root.button(cx, ids!(sneak_btn)).clicked(actions) {
                b.dispatch(Intent::Aisle(Action::SneakViewNow));
                return true;
            }
            if self.root.button(cx, ids!(live_cadence_basis)).clicked(actions) {
                b.dispatch(Intent::Aisle(Action::ToggleLiveCadenceBasis));
                return true;
            }
            if self.root.button(cx, ids!(live_cadence_rate)).clicked(actions) {
                b.dispatch(Intent::Aisle(Action::CycleLiveCadenceRate));
                return true;
            }
            if self.root.button(cx, ids!(run_record_video)).clicked(actions) {
                let next = b.aisle().is_some_and(|w| !w.record_video);
                b.dispatch(Intent::Aisle(Action::SetRecordVideo(next)));
                return true;
            }
            if self.root.button(cx, ids!(run_record_fps)).clicked(actions) {
                b.dispatch(Intent::Aisle(Action::CycleRecordVideoFps));
                return true;
            }
        }
        if self.page == "aisle_evidence" {
            if self.root.button(cx, ids!(ev_view_both)).clicked(actions) {
                self.ev_view_mode = EvidenceViewMode::Both;
                return true;
            }
            if self.root.button(cx, ids!(ev_view_video)).clicked(actions) {
                self.ev_view_mode = EvidenceViewMode::Video;
                return true;
            }
            if self.root.button(cx, ids!(ev_view_curve)).clicked(actions) {
                self.ev_view_mode = EvidenceViewMode::Curve;
                return true;
            }
            match self.root.replay_scrubber(cx, ids!(run_scrubber)).action(actions) {
                ReplayScrubberAction::Seek(v) => {
                    self.run_replay.pause();
                    self.run_replay.seek_norm(v);
                    return true;
                }
                ReplayScrubberAction::TogglePlay => {
                    self.run_replay.toggle_play(std::time::Instant::now());
                    return true;
                }
                ReplayScrubberAction::StepBack => {
                    self.run_replay.step_back();
                    return true;
                }
                ReplayScrubberAction::StepForward => {
                    self.run_replay.step_forward();
                    return true;
                }
                ReplayScrubberAction::None => {}
            }
            let trial = if let Some(i) = self.root.drop_down(cx, ids!(task_filter)).selected(actions) {
                self.run_history.choose_group(i)
            } else if let Some(i) = self.root.drop_down(cx, ids!(range_filter)).selected(actions) {
                self.run_history.page_start(i)
            } else if let Some(i) = self.root.drop_down(cx, ids!(trial_selector)).selected(actions) {
                self.run_history.choose_run(i)
            } else if self.root.button(cx, ids!(previous)).clicked(actions) {
                self.run_history.step(-1)
            } else if self.root.button(cx, ids!(next)).clicked(actions) {
                self.run_history.step(1)
            } else { None };
            if let Some(idx) = trial {
                b.dispatch(Intent::Aisle(Action::SelectTrial(idx)));
                return true;
            }
        }
        if self.page == "aisle_scene" {
            if let Some(photo) = actions.iter().find_map(|a| a.downcast_ref::<survey::ModelSelectedPhoto>()) {
                self.survey_open = false;
                self.composer_open = true;
                self.root.scene_editor_pane(cx, ids!(composer)).model_photo(cx, &photo.0, photo.1);
                return true;
            }
            if self.root.button(cx, ids!(composer_mode)).clicked(actions) {
                self.composer_open = true;
                self.survey_open = false;
                return true;
            }
            if self.root.button(cx, ids!(asset_mode)).clicked(actions) {
                self.survey_open = true;
                self.composer_open = false;
                return true;
            }
            if self.root.button(cx, ids!(conditions_mode)).clicked(actions) {
                self.survey_open = false;
                self.composer_open = false;
            }
        }
        if self.page == "aisle_robot" {
            if let Some(idx) = self.root.drop_down(cx, ids!(robot_choice)).selected(actions) {
                let robot = if idx == 1 { Robot::G1 } else { Robot::Nano };
                b.dispatch(Intent::Aisle(Action::Select(robot)));
                return true;
            }
            if self.root.button(cx, ids!(import_calibration)).clicked(actions) {
                let path = self.root.text_input(cx, ids!(calibration_path)).text();
                b.dispatch(Intent::Aisle(Action::ImportCalibration(path.into())));
                return true;
            }
            for (id, mode) in [(ids!(robot_mode) as &[LiveId], RobotMode::Model), (ids!(cameras_mode), RobotMode::Cameras), (ids!(hardware_mode), RobotMode::Hardware)] {
                if self.root.button(cx, id).clicked(actions) {
                    self.robot_mode = mode;
                    self.joint_robot = None;
                    return true;
                }
            }
            if self.root.button(cx, ids!(joint_mode)).clicked(actions) { self.robot_mode = RobotMode::Joints; }
            if self.handle_joint_inspector(cx, actions, b) { return true; }
        }
        let Some(_) = b.aisle() else {
            return false;
        };
        if self.root.button(cx, ids!(room_details)).clicked(actions) {
            self.detailed_trial = if self.detailed_trial.is_some() {
                None
            } else {
                b.aisle().and_then(|w| w.selected.clone())
            };
            return true;
        }
        if self.root.button(cx, ids!(connect)).clicked(actions) {
            let alias = self.root.text_input(cx, ids!(node)).text();
            b.dispatch(Intent::Aisle(Action::ConnectWorker(alias)));
            return true;
        }
        for (id, side) in [
            (ids!(previous_change) as &[LiveId], RevisionSide::Previous),
            (ids!(current_change), RevisionSide::Current),
        ] {
            if self.root.button(cx, id).clicked(actions) {
                let target = b.aisle().and_then(|w| {
                    let frame = w.change_frame(side)?;
                    Some((w.dataset_for(&frame.trial)?, frame.time_s))
                });
                if let Some((dataset, time)) = target {
                    b.dispatch(Intent::OpenFolder(dataset));
                    b.dispatch(Intent::Seek(time));
                } else {
                    b.dispatch(Intent::Aisle(Action::ExportChange(side)));
                }
                return true;
            }
        }
        if self.root.button(cx, ids!(replay)).clicked(actions) {
            if let Some(path) = b.aisle().and_then(|w| w.dataset.clone()) {
                b.dispatch(Intent::OpenFolder(path));
            }
            return true;
        }
        for (id, act) in [
            (ids!(inspect) as &[LiveId], Action::Inspect),
            (ids!(standard), Action::Fixture(false)),
            (ids!(compliant), Action::Fixture(true)),
            (ids!(onboard), Action::ToggleOnboardContext),
            (ids!(device_mode), Action::ShowDevice),
            (ids!(room_baseline), Action::ToggleRoomBaseline),
            (ids!(device_replay), Action::DevicePreflight(None)),
            (ids!(device_stop), Action::Stop),
            (ids!(device_folder), Action::OpenPreflight),
            (ids!(trial_mode), Action::ShowEvaluation(false)),
            (ids!(decision_rgb), Action::InspectDecision),
            (ids!(evaluation_mode), Action::ShowEvaluation(true)),
            (ids!(earlier_failure), Action::SelectFailure(false)),
            (ids!(later_failure), Action::SelectFailure(true)),
            (ids!(conditions_mode), Action::EditRoom(false)),
            (ids!(clear_calibration), Action::ClearCalibration),
            (ids!(review_controller), Action::ReviewController),
            (ids!(older), Action::OlderPlan),
            (ids!(newer), Action::NewerPlan),
            (ids!(clock), Action::ToggleObservationClock),
            (ids!(period), Action::CycleBackgroundPeriod),
            (ids!(sample_job), Action::Worker(WorkerAction::Sample)),
            (ids!(local_run), Action::Workers(false)),
            (ids!(refresh), Action::Worker(WorkerAction::Refresh)),
            (ids!(queue_stream), Action::Worker(WorkerAction::Stream)),
            (
                ids!(queue_background),
                Action::Worker(WorkerAction::Observations),
            ),
            (ids!(older_job), Action::Worker(WorkerAction::Previous)),
            (ids!(newer_job), Action::Worker(WorkerAction::Next)),
            (ids!(cancel_job), Action::Worker(WorkerAction::Cancel)),
            (ids!(fetch_job), Action::Worker(WorkerAction::Fetch)),
            (ids!(entrance_demo), Action::EntranceDemo),
            (ids!(dual_demo), Action::DualTransfer),
            (ids!(pair_demo), Action::PairDemo),
            (ids!(grasp_video), Action::CycleGraspVideo),
            (ids!(grasp_mode), Action::ToggleMobileGrasp),
            (ids!(start_run), Action::Run),
            (ids!(scene_left_grasp), Action::SceneLeftGrasp),
            (ids!(scene_right_grasp), Action::SceneRightGrasp),
            (ids!(fixed_right_grasp), Action::FixedRightGrasp),
            (ids!(stop_run), Action::Stop),
            (ids!(folder), Action::Open),
            (ids!(export), Action::Export),
            (ids!(generate_skill), Action::GenerateSkill),
            (ids!(choose_skill_data), Action::ChooseSkillData),
            (ids!(open_skill), Action::OpenSkill),
        ] {
            if self.root.button(cx, id).clicked(actions) {
                b.dispatch(Intent::Aisle(act));
                return true;
            }
        }
        if self.root.button(cx, ids!(device_listen)).clicked(actions) {
            let endpoint = self.root.text_input(cx, ids!(device_endpoint)).text();
            b.dispatch(Intent::Aisle(Action::DevicePreflight(Some(endpoint))));
            return true;
        }
        let compare = self
            .root
            .button(cx, ids!(compare_archives))
            .clicked(actions);
        if compare || self.root.button(cx, ids!(verify_archive)).clicked(actions) {
            let archive = self
                .root
                .text_input(cx, ids!(archive_path))
                .text()
                .trim()
                .to_owned();
            let baseline = compare.then(|| {
                self.root
                    .text_input(cx, ids!(baseline_path))
                    .text()
                    .trim()
                    .to_owned()
            });
            b.dispatch(Intent::Aisle(Action::Evaluate { archive, baseline }));
            return true;
        }
        if self.root.button(cx, ids!(save_environment)).clicked(actions) {
            let ambient = self.root.text_input(cx, ids!(room_ambient)).text();
            let friction = self.root.text_input(cx, ids!(room_friction)).text();
            b.dispatch(Intent::Aisle(Action::SetRoomEnvironment { ambient, friction }));
            return true;
        }
        let reference = self.root.button(cx, ids!(reference)).clicked(actions);
        let revise = self.root.button(cx, ids!(revise_codex)).clicked(actions);
        if reference || revise || self.root.button(cx, ids!(codex)).clicked(actions) {
            let input = self.root.text_input(cx, ids!(instruction));
            let existing = input.text().trim().to_owned();
            let task = if !existing.is_empty() {
                existing
            } else {
                let fallback = active_scene_instruction(b).unwrap_or_else(|| REFERENCE.to_string());
                input.set_text(cx, &fallback);
                fallback
            };
            b.dispatch(Intent::Aisle(Action::Prepare {
                task,
                planner: if reference {
                    Planner::Reference
                } else {
                    Planner::Codex
                },
                revise,
            }));
            return true;
        }
        false
    }
}


fn active_scene_instruction(b:&dyn Backend)->Option<String> {
    let w=b.aisle()?;
    let store=dorobot_studio_core::survey::Survey::new(dorobot_studio_core::runtime::user_data().join("aisle/survey"));
    let (_,path)=store.active_task_for(w.robot.name()).ok()??;
    let t:dorobot_studio_core::survey::task::BoundTask=serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    Some(t.instruction)
}
