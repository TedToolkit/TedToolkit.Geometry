use solidcore_record::brep::Brep;
use solidcore_tess::{MeshSpec, MeshTolerance, mesh, plan};
use std::{error::Error, fs::File, path::Path};

pub fn run(path: &Path) -> Result<(), Box<dyn Error>> {
    let body: Brep = serde_json::from_reader(File::open(path)?)?;
    body.validate()?;
    let size = super::pole_reach::extent(&body)?;
    let tolerance = MeshTolerance::export_of(size);
    let spec = MeshSpec::chord(tolerance.chord);
    let (before, _) = plan(&body, &tolerance, size)?;
    let (shaped, stats) = mesh(&body, &spec, size, None)?;
    let (mesh, refused) = shaped.evaluate();
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Rivet sheet faces were refused: {stats:?}, {refused:?}").into());
    }
    let mut faces = vec![0; body.faces.len()];
    for (&t, &face) in mesh.triangles.iter().zip(&mesh.tri_face) {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        let n = t.iter().map(|&i| mesh.normals[i as usize]).fold([0.0; 3], |s, n| [s[0] + n.x, s[1] + n.y, s[2] + n.z]);
        let facet = super::cross([b.x - a.x, b.y - a.y, b.z - a.z], [c.x - a.x, c.y - a.y, c.z - a.z]);
        if super::dot(facet, n) <= 0.0 {
            return Err(format!("A triangle on rivet sheet face {face} folds").into());
        }
        faces[face as usize] += 1;
    }
    let (welded, refused) = shaped.welded()?;
    if !refused.is_empty() || faces.contains(&0) {
        return Err("A rivet sheet face did not survive welding".into());
    }
    super::measure_mesh("rivet-sheet", &welded);
    println!("rivet-spec\t{size:.17e}\t{:.17e}\t{:.17e}", spec.chord, spec.min_angle);
    println!("rivet-topology\t{}\t{}\t{}", body.vertices.len(), body.edges.len(), body.faces.len());
    print!("rivet-faces");
    for count in faces { print!("\t{count}"); }
    println!();
    print!("rivet-edge-samples");
    for (a, b) in before.edges.iter().zip(&shaped.edges) { print!("\t{}\t{}", a.len(), b.len()); }
    println!();
    Ok(())
}
