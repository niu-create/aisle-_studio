use super::*;
use dorobot_studio_core::survey::{asset::Shape, templates::PhotoFit};
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
pub(super) struct Entry {
    #[serde(flatten)]
    pub fit: PhotoFit,
    pub name: Option<String>,
    pub target: Option<String>,
    pub support: Option<Support>,
}

#[derive(Serialize)]
pub(super) struct Workcell {
    tables: Vec<Table>,
    boxes: Vec<(String, String)>,
}

#[derive(Serialize)]
struct Table {
    link: Support,
    name: String,
    z_mm: f64,
}

impl Workcell {
    pub fn read(scene: &Scene, assets: &HashMap<Revision, Asset>) -> Result<Self,String> {
        let mut tables = Vec::new();
        let mut boxes = Vec::new();
        for obj in &scene.instances {
            let a = assets.get(&obj.asset).ok_or("请先载入工位引用的资产。")?;
            if a.physics.movable.value {
                if a.mesh.is_none() && a.physics.shape == Shape::Box {
                    boxes.push((obj.id.clone(),obj.name.clone()));
                }
            } else {
                for s in &a.geometry.surfaces {
                    tables.push(Table {
                        link: Support { instance: obj.id.clone(), surface: s.name.clone() },
                        name: format!("{} / {}", obj.name, s.name),
                        z_mm: 1000. * (obj.position_m[2] + s.center_m[2]),
                    });
                }
            }
        }
        if tables.is_empty() { return Err("请先打开带固定桌面的工位，或先创建并保存工作台。".into()); }
        Ok(Self { tables, boxes })
    }

    pub fn update(&self, entry: Entry, scene: &Scene, assets: &HashMap<Revision, Asset>,
                  store: &Survey) -> Result<Scene,String> {
        let Entry { mut fit, target, support, .. } = entry;
        let table = self.tables.iter().find(|t| Some(&t.link)==support.as_ref())
            .ok_or("请选择当前工位的固定支撑面。")?;
        if fit.kind != "box" { return Err("桌面更新只接受方块。".into()); }
        fit.values[5] = table.z_mm;
        fit.sources[5] = "support".into();
        let mut draft = fit.asset().map_err(|e|e.to_string())?;
        let [rx,ry,heading] = scene.registration.robot_xy_yaw;
        let (s,c) = heading.to_radians().sin_cos();
        let [_,_,_,x,y,z,angle] = fit.values;
        let pos = [rx+(c*x-s*y)/1000., ry+(s*x+c*y)/1000., z/1000.];
        let mut next = scene.clone();
        let mut preview = Revision { id: "workcell-preview".into(), revision: 1 };
        while assets.contains_key(&preview) { preview.revision += 1; }
        draft.id = preview.id.clone();
        draft.revision = preview.revision;
        draft.name = store.unique_asset_name("桌面方块");
        let changed_id = if let Some(id) = target {
            if !self.boxes.iter().any(|(known,_)| known==&id) { return Err("待更新的方块已失效。".into()); }
            let obj = next.instances.iter_mut().find(|obj| obj.id==id).ok_or("找不到原方块。")?;
            let mut physics = assets[&obj.asset].physics.clone();
            if fit.appearance.is_some() {
                physics.appearance = draft.physics.appearance;
            }
            draft.physics = physics;
            draft.geometry = draft.calculate_geometry().map_err(|e|e.to_string())?;
            obj.asset = preview.clone();
            obj.position_m = pos;
            obj.support = support;
            id
        } else {
            next.place_on(&draft,pos,support).map_err(|e|e.to_string())?
        };
        let index = next.instances.iter().position(|obj|obj.id==changed_id).ok_or("无法更新方块。")?;
        next.instances[index].yaw_deg = heading + angle;
        let previous_issues = scene.issues(assets);
        let mut revised = assets.clone();
        revised.insert(preview,draft.clone());
        for issue in next.issues(&revised) {
            if issue.instance == changed_id || !previous_issues.contains(&issue) {
                return Err(format!("位置核对失败 · {}", issue.message));
            }
        }
        draft.id.clear();
        draft.revision = 0;
        let saved = store.save_asset(&draft).map_err(|e|e.to_string())?;
        next.instances[index].asset = Revision { id: saved.id, revision: saved.revision };
        Ok(next)
    }
}
