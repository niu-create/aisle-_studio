use super::*;

impl Mesh {
    /// Join every flat pair of triangles with matching materials into a quad. Leaves other faces alone.
    pub fn join_flat_triangles(&mut self) {
        let triangles: Ids = (0..self.faces.len()).filter(|&i| self.faces[i].indices.len() == 3).collect();
        let mut selection = Selection::new();
        // No candidate pairs is not an error here: the mesh is simply kept as imported.
        let _ = self.join_triangles(&triangles, &mut selection);
    }

    pub(super) fn join_triangles(
        &mut self,
        selected: &Ids,
        selection: &mut Selection,
    ) -> Result<()> {
        // Include unselected owners when checking whether a shared edge is manifold.
        let mut owners = BTreeMap::new();
        for &i in selected {
            let f = &self.faces[i];
            if f.indices.len() == 3 {
                for (a, b) in f.edges() {
                    owners.entry(edge(a, b)).or_insert_with(Vec::new);
                }
            }
        }
        for (i, face) in self.faces.iter().enumerate() {
            for (a, b) in face.edges() {
                if let Some(faces) = owners.get_mut(&edge(a, b)) {
                    faces.push(i);
                }
            }
        }

        let mut candidates = Vec::new();
        for (diagonal, faces) in owners {
            let [a, b] = faces.as_slice() else { continue };
            if selected.contains(a) && selected.contains(b) {
                if let Some((quality, ring)) = self.quad_candidate(*a, *b, diagonal) {
                    candidates.push((quality, *a, *b, ring));
                }
            }
        }
        ensure!(
            !candidates.is_empty(),
            "Select adjacent coplanar triangles with matching materials"
        );
        // Prefer rectangular pairs on a tessellated panel. Face indices break ties reproducibly.
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut paired = BTreeSet::new();
        let mut dropped = BTreeSet::new();
        for (_, first, second, ring) in candidates {
            if !paired.contains(&first) && !paired.contains(&second) {
                self.faces[first].indices = ring.to_vec();
                paired.extend([first, second]);
                dropped.insert(second);
            }
        }
        let mut retained = Vec::with_capacity(self.faces.len() - dropped.len());
        selection.clear();
        for (i, face) in self.faces.drain(..).enumerate() {
            if !dropped.contains(&i) {
                if selected.contains(&i) {
                    selection.insert(Element::Face(retained.len()));
                }
                retained.push(face);
            }
        }
        self.faces = retained;
        Ok(())
    }

    fn quad_candidate(
        &self,
        first: usize,
        second: usize,
        diagonal: (usize, usize),
    ) -> Option<(f64, [usize; 4])> {
        let (f, g) = (&self.faces[first], &self.faces[second]);
        if f.indices.len() != 3
            || g.indices.len() != 3
            || f.color != g.color
            || f.finish != g.finish
        {
            return None;
        }
        let (a, b) = f.edges().find(|&(x, y)| edge(x, y) == diagonal)?;
        if !g.edges().any(|pair| pair == (b, a)) {
            return None;
        }
        let opposite = |face: &Face| face.indices.iter().copied().find(|&i| i != a && i != b);
        let ring = [a, opposite(g)?, b, opposite(f)?];
        let normal = self.normal(f);
        // A different diagonal may be used by the runtime tessellator. Only remove flat seams.
        if normal.dot(self.normal(g)) < 1.0 - 1e-10 {
            return None;
        }
        let points = ring.map(|i| self.point(i));
        let mut skew: f64 = 0.;
        for i in 0..4 {
            let incoming = (points[i] - points[(i + 3) % 4]).normalize_or_zero();
            let outgoing = (points[(i + 1) % 4] - points[i]).normalize_or_zero();
            if incoming.cross(outgoing).dot(normal) <= 1e-8 {
                return None;
            }
            skew = skew.max(incoming.dot(outgoing).abs());
        }
        Some((skew, ring))
    }
}
