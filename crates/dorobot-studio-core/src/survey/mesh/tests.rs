use super::*;
use crate::survey::scene::viewport::{Camera, Viewport};

fn watertight(m: &Mesh) -> Result<()> {
    m.tessellate()?;
    let mut uses = BTreeMap::<_, Vec<_>>::new();
    for f in &m.faces {
        for (a, b) in f.edges() {
            uses.entry(edge(a, b)).or_default().push((a, b));
        }
    }
    for halves in uses.values() {
        ensure!(
            halves.len() == 2 && halves[0].0 == halves[1].1 && halves[0].1 == halves[1].0,
            "Invalid seam {halves:?}"
        );
    }
    Ok(())
}

#[test]
fn triangle_pairs_recover_cube_quads_and_preserve_surface_and_selection() -> Result<()> {
    let cube = Mesh::primitive(0);
    let mut mesh = cube.clone();
    mesh.faces = cube.tessellate()?.triangles.into_iter()
        .map(|indices| Face::new(indices.into())).collect();
    let mut selection = mesh.all(Mode::Face);
    let area = mesh.selected_area_m2(&mesh.tessellate()?, &selection);
    mesh.edit(&mut selection, Tool::TrisToQuads, 0, 0.)?;
    assert_eq!(mesh.vertices, cube.vertices);
    assert_eq!(mesh.faces.len(), 6);
    assert!(mesh.faces.iter().all(|face| face.indices.len() == 4));
    assert_eq!(selection, mesh.all(Mode::Face));
    assert_eq!(area, mesh.selected_area_m2(&mesh.tessellate()?, &selection));
    watertight(&mesh)
}

#[test]
fn triangle_pairs_preserve_creases_seams_and_unmatched_faces() -> Result<()> {
    let mut panel = Mesh::primitive(1);
    panel.faces = vec![Face::new(vec![0, 1, 2]), Face::new(vec![0, 2, 3])];
    for case in ["crease", "color", "finish", "winding", "third owner", "partial", "concave"] {
        let mut mesh = panel.clone();
        match case {
            "crease" => mesh.vertices[1][2] += 0.055,
            "color" => mesh.faces[1].color = [20, 40, 60],
            "finish" => mesh.faces[1].finish.roughness = 0.4,
            "winding" => mesh.faces[1].indices.reverse(),
            "third owner" => mesh.faces.push(mesh.faces[1].clone()),
            "concave" => mesh.vertices[2] = [-0.18, -0.18, 0.],
            _ => {}
        }
        let mut selected = Selection::from([Element::Face(0), Element::Face(1)]);
        if case == "partial" { selected.remove(&Element::Face(0)); }
        let before = (mesh.clone(), selected.clone());
        assert!(mesh.edit(&mut selected, Tool::TrisToQuads, 0, 0.).is_err(), "{case}");
        assert_eq!((mesh, selected), before, "{case}");
    }
    panel.vertices.push([0.75, -0.25, 0.]);
    panel.faces.push(Face::new(vec![1, 4, 2]));
    let mut selection = panel.all(Mode::Face);
    panel.edit(&mut selection, Tool::TrisToQuads, 0, 0.)?;
    assert_eq!(panel.faces[0].indices.len(), 4);
    assert_eq!(panel.faces[1].indices, [1, 4, 2]);
    assert_eq!(selection, panel.all(Mode::Face));
    Ok(())
}

#[test]
fn linked_selection_respects_unwelded_shells_and_loose_vertices() {
    let shell = Collider { name: "shell".into(), center_m: [0.; 3], size_m: [1.; 3] };
    let mut mesh = Mesh::from_boxes(&[shell.clone(), shell]);
    mesh.vertices.push([0., 0., 0.]);
    for (mode, seed, count) in [
        (Mode::Face, Element::Face(2), 6),
        (Mode::Edge, Element::Edge(0, 1), 12),
        (Mode::Vertex, Element::Vertex(0), 8),
    ] {
        let linked = mesh.select_linked(mode, &Selection::from([seed]));
        assert_eq!(linked.len(), count);
        assert!(mesh.selected_vertices(&linked).iter().all(|v| *v < 8));
        assert!(mesh.select_linked(mode, &Selection::new()).is_empty());
    }
    let loose = Selection::from([Element::Vertex(16)]);
    assert_eq!(mesh.select_linked(Mode::Vertex, &loose), loose);
    assert_eq!(mesh.select_linked(Mode::Face, &Selection::from([Element::Face(0), Element::Face(7)])), mesh.all(Mode::Face));
}
#[test]
fn primitives_bounds_winding_and_visible_picking() -> Result<()> {
    for kind in [0, 2, 3] {
        let m = Mesh::primitive(kind);
        watertight(&m)?;
        assert_eq!(m.bounds().0[2], 0.);
    }
    let m = Mesh::primitive(0);
    let t = m.tessellate()?;
    let mut c = Camera::for_mesh(&m);
    c.planar();
    let v = Viewport::modeling(&m, &t, c, Mode::Vertex, &Selection::new());
    let p = c.project([0., 0., 0.5]);
    assert_eq!(
        v.pick_mesh(&m, c, Mode::Face, p[0], p[1]),
        Some(Element::Face(1))
    );
    for (mode, pos, want) in [
        (Mode::Vertex, m.vertices[7], Element::Vertex(7)),
        (Mode::Edge, [0.25, 0., 0.5], Element::Edge(5, 7)),
    ] {
        let p = c.project(pos);
        assert_eq!(v.pick_mesh(&m, c, mode, p[0], p[1]), Some(want));
    }
    assert_eq!(v.pick_mesh(&m, c, Mode::Face, 0., 0.), None);
    Ok(())
}
#[test]
fn connected_extrusion_inset_subdivision_and_loop_cut() -> Result<()> {
    let mut m = Mesh::primitive(0);
    let mut s = Selection::from([Element::Face(1)]);
    m.edit(&mut s, Tool::Extrude, 3, 0.2)?;
    assert!((m.bounds().1[2] - 0.7).abs() < 1e-10);
    watertight(&m)?;
    m.edit(&mut s, Tool::Inset, 0, 0.25)?;
    watertight(&m)?;
    m.edit(&mut s, Tool::Subdivide, 0, 0.)?;
    assert_eq!(s.len(), 4);
    watertight(&m)?;
    let mut cube = Mesh::primitive(0);
    let mut edge = Selection::from([Element::Edge(0, 1)]);
    cube.edit(&mut edge, Tool::LoopCut, 0, 0.3)?;
    assert_eq!(
        (cube.vertices.len(), cube.faces.len(), edge.len()),
        (12, 10, 4)
    );
    watertight(&cube)
}
#[test]
fn side_face_extrusion_explains_a_parallel_axis_and_follows_its_normal() -> Result<()> {
    let cube = Mesh::primitive(0);
    let side = (0..cube.faces.len())
        .find(|&i| cube.normal(&cube.faces[i]).x > 0.9)
        .expect("a +X face");
    let mut m = cube.clone();
    let mut s = Selection::from([Element::Face(side)]);
    let error = m.edit(&mut s, Tool::Extrude, 2, 0.2).unwrap_err().to_string();
    assert!(error.contains("Extruding along Z would flatten"), "{error}");
    let mut m = cube.clone();
    let mut s = Selection::from([Element::Face(side)]);
    m.edit(&mut s, Tool::Extrude, 3, 0.2)?;
    assert!((m.bounds().1[0] - cube.bounds().1[0] - 0.2).abs() < 1e-10);
    watertight(&m)
}
#[test]
fn bevel_split_dissolve_merge_delete_and_cap() -> Result<()> {
    let mut m = Mesh::primitive(0);
    let mut s = Selection::from([Element::Vertex(7)]);
    m.edit(&mut s, Tool::Bevel, 0, 0.2)?;
    assert_eq!((m.vertices.len(), m.faces.len()), (10, 7));
    watertight(&m)?;
    let mut cube = Mesh::primitive(0);
    let mut s = Selection::from([Element::Vertex(4), Element::Vertex(7)]);
    cube.edit(&mut s, Tool::Split, 0, 0.)?;
    watertight(&cube)?;
    assert_eq!(cube.faces.len(), 7);
    cube.edit(&mut s, Tool::Dissolve, 0, 0.)?;
    watertight(&cube)?;
    assert_eq!(cube.faces.len(), 6);
    cube.edit(&mut s, Tool::Delete, 0, 0.)?;
    assert_eq!(cube.faces.len(), 5);
    let mut rim = Selection::from([4, 5, 6, 7].map(Element::Vertex));
    cube.edit(&mut rim, Tool::Fill, 0, 0.)?;
    watertight(&cube)?;
    let mut pair = Selection::from([Element::Vertex(4), Element::Vertex(5)]);
    cube.edit(&mut pair, Tool::Merge, 0, 0.)?;
    watertight(&cube)?;
    assert_eq!(cube.vertices.len(), 7);
    Ok(())
}
#[test]
fn transforms_material_and_interchange_survive_round_trip() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let mut m = Mesh::primitive(2);
    let mut s = m.all(Mode::Face);
    m.edit(&mut s, Tool::Rotate, 0, 31.)?;
    m.edit(&mut s, Tool::Scale, 3, 1.5)?;
    m.edit(&mut s, Tool::Move, 1, -0.4)?;
    m.edit(&mut s, Tool::Mirror, 0, 0.)?;
    watertight(&m)?;
    let mut one = Selection::from([Element::Face(0)]);
    m.edit(&mut one, Tool::Paint([33, 110, 208]), 0, 0.)?;
    let obj = temp.path().join("part.obj");
    export_mesh(&obj, &m)?;
    assert_eq!(import_mesh(&obj)?[0].1, m);
    let glb = temp.path().join("part.glb");
    let finish = SurfaceFinish { roughness: 0.125, metallic: 0.75 };
    m.edit(&mut one, Tool::SetFinish(finish), 0, 0.)?;
    export_mesh(&glb, &m)?;
    let decoded = import_mesh(&glb)?.remove(0).1;
    // glTF stores triangles. Import joins each flat pair back into a quad over the same surface.
    let triangles = m.tessellate()?.triangles.len();
    assert_eq!(decoded.tessellate()?.triangles.len(), triangles);
    assert!(decoded.faces.len() < triangles);
    assert!(decoded.faces.iter().any(|f| f.indices.len() == 4));
    assert!(decoded.faces.iter().any(|f| f.color == [33, 110, 208] && f.finish == finish));
    assert!(decoded.faces.iter().any(|f| f.finish == SurfaceFinish::default()));
    watertight(&decoded)?;
    for (p, q) in [m.bounds().0, m.bounds().1]
        .iter()
        .zip([decoded.bounds().0, decoded.bounds().1])
    {
        for k in 0..3 {
            assert!((p[k] - q[k]).abs() < 1e-6);
        }
    }
    m.edit(&mut one, Tool::Duplicate, 0, 0.3)?;
    assert!(one.iter().all(|item| matches!(item, Element::Face(i) if m.faces[*i].finish == finish)));
    m.edit(&mut one, Tool::Reverse, 0, 0.)?;
    m.tessellate()?;
    Ok(())
}
#[test]
fn concave_obj_negative_indices_and_invalid_input() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let path = temp.path().join("concave.obj");
    std::fs::write(
        &path,
        "v 0 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 1 2 0\nv 0 2 0\nf -6 -5 -4 -3 -2 -1\n",
    )?;
    let m = import_mesh(&path)?.remove(0).1;
    let t = m.tessellate()?;
    let area: f64 = t
        .triangles
        .iter()
        .map(|tri| {
            let [a, b, c] = tri.map(|i| m.point(i));
            (b - a).cross(c - a).length() / 2.
        })
        .sum();
    assert!((area - 3.).abs() < 1e-9);
    assert!((m.selected_area_m2(&t, &m.all(Mode::Face)) - area).abs() < 1e-9);
    assert!((m.selected_length_m(&m.all(Mode::Edge)) - 8.).abs() < 1e-9);
    let cube = Mesh::primitive(0);
    assert_eq!(cube.selected_length_m(&cube.all(Mode::Edge)), 6.);
    assert_eq!(cube.selected_area_m2(&cube.tessellate()?, &Selection::from([Element::Face(2), Element::Face(4)])), 0.5);
    std::fs::write(&path, "v 0 0 0\nf 1 2 777\n")?;
    assert!(import_mesh(&path).is_err());
    Ok(())
}

#[test]
fn draw_and_bridge_open_faces_and_retry_room_import() -> Result<()> {
    use crate::survey::{asset::Asset, Survey};
    let mut mesh = Mesh::primitive(1);
    mesh.add_polygon(&[
        (None, [1., -0.25, 0.]),
        (None, [1.5, -0.25, 0.]),
        (None, [1.5, 0.25, 0.]),
        (None, [1., 0.25, 0.]),
    ])?;
    let mut selection = Selection::from([Element::Edge(1, 2), Element::Edge(4, 7)]);
    mesh.edit(&mut selection, Tool::Bridge, 0, 0.)?;
    assert_eq!(mesh.tessellate()?.triangles.len(), 6);
    let tmp = tempfile::tempdir()?;
    let survey = Survey::new(tmp.path().into());
    let asset = Asset {
        name: "Shelf".into(),
        mesh: Some(mesh),
        ..Default::default()
    };
    let first = survey.import_mesh_asset(&asset)?;
    assert_eq!(survey.import_mesh_asset(&asset)?, first);
    assert_eq!(survey.assets()?.len(), 1);
    // Another mesh under the same name becomes a numbered asset that later saves accept.
    let other = Asset {
        name: "Shelf".into(),
        mesh: Some(Mesh::primitive(0)),
        ..Default::default()
    };
    let second = survey.import_mesh_asset(&other)?;
    assert_eq!((first.name.as_str(), second.name.as_str()), ("Shelf", "Shelf (2)"));
    assert_eq!(survey.import_mesh_asset(&other)?, second);
    assert_eq!(survey.assets()?.len(), 2);
    assert_eq!(survey.save_asset(&second)?.revision, 2);
    assert_eq!(survey.save_asset(&first)?.revision, 2);
    Ok(())
}

#[test]
fn selection_normal_follows_selected_faces_and_reports_cancelling_normals() {
    let cube = Mesh::primitive(0);
    for (i, face) in cube.faces.iter().enumerate() {
        let n = cube.normal(face);
        let normal = cube.selection_normal(&Selection::from([Element::Face(i)])).unwrap();
        assert!((normal - n.normalize()).length() < 1e-9, "face {i}");
    }
    let top = (0..cube.faces.len()).max_by(|&a, &b| {
        cube.normal(&cube.faces[a]).z.total_cmp(&cube.normal(&cube.faces[b]).z)
    }).unwrap();
    let bottom = (0..cube.faces.len()).min_by(|&a, &b| {
        cube.normal(&cube.faces[a]).z.total_cmp(&cube.normal(&cube.faces[b]).z)
    }).unwrap();
    assert!(cube.selection_normal(&Selection::from([Element::Face(top), Element::Face(bottom)])).is_none());
    // A vertex selection uses the faces around it, so a cube corner points out diagonally.
    let corner = cube.selection_normal(&Selection::from([Element::Vertex(0)])).unwrap();
    assert!(corner.x.abs() > 0.5 && corner.y.abs() > 0.5 && corner.z.abs() > 0.5, "{corner:?}");
}
