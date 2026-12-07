use solidcore_step::{
    geom::{Curve, Surface},
    p21::{self, Error, Param},
    read::{Reader, Units},
    units,
    write::{GeomWriter, Writer, real, string},
};
use std::{error::Error as StdError, f64::consts::{FRAC_PI_2, PI}, sync::Arc};

#[path = "step_analytic_records.rs"]
mod analytic_records;

const ANALYTIC: &str = include_str!("../../Step/step_analytic.stp");
const UNIT_CONTEXT: &str = include_str!("../../Step/step_unit_context.stp");
const CLOSED_SPLINE_CYLINDER: &str =
    include_str!("../../../../.reference/solidcore-legacy/crates/solidcore-step/tests/fixtures/closed-spline-cylinder.step");
const ASSEMBLY_EXTRACT: &str =
    include_str!("../../../../.reference/solidcore-legacy/crates/solidcore-ops/tests/data/assembly_extract.stp");
const SIMPLE: &str = r#"ISO-10303-21;
HEADER;FILE_DESCRIPTION((''),'2;1');
FILE_NAME('a','',(''),(''),'','sys','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#1=CARTESIAN_POINT('p',(0.,1.5E1,-2));
/* c */ #2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#3=X('it''s','\X2\00E9\X0\',$,#1,LENGTH_MEASURE(1.E-3),"0F");
ENDSEC;
END-ISO-10303-21;
"#;

fn data(body: &str) -> String {
    format!("ISO-10303-21;DATA;{body}ENDSEC;END-ISO-10303-21;")
}

fn emit(name: &str, values: &[f64]) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn emit_text(name: &str, value: &str) {
    print!("{name}");
    for byte in value.bytes() {
        print!("\t{byte}");
    }
    println!();
}

fn unit_contexts() -> Result<(), Box<dyn StdError>> {
    use solidcore_record::step::{p21 as record_p21, units as record_units};

    let exchange = p21::parse(UNIT_CONTEXT)?;
    let record = record_p21::parse(UNIT_CONTEXT)?;
    let mut factors = Vec::new();
    for id in [1, 2, 3, 4, 5, 11, 13, 17, 19, 21, 23, 999] {
        let legacy = units::unit_factor(&exchange, id).map(|(_, factor)| factor);
        let canonical = record_units::unit_factor(&record, id).map(|(_, factor)| factor);
        assert_eq!(legacy, canonical, "unit #{id}");
        factors.push(canonical.unwrap_or(0.));
    }
    emit("unit-conversion-chains", &factors);

    let mut contexts = Vec::new();
    for id in [40, 41, 42, 43, 999] {
        let legacy = units::context(&exchange, id);
        let canonical = record_units::context(&record, id);
        assert_eq!((legacy.units.len, legacy.units.ang, legacy.uncertainty),
            (canonical.units.len, canonical.units.ang, canonical.uncertainty), "context #{id}");
        contexts.extend([canonical.units.len, canonical.units.ang, canonical.uncertainty.unwrap_or(0.)]);
    }
    emit("unit-context-order", &contexts);
    Ok(())
}

fn write_exchange() -> Result<(), Box<dyn StdError>> {
    let numbers = [1.0, 1e-6, -2.5e20, 3.0e100, -0.0, f64::from_bits(1), f64::MAX,
        f64::NEG_INFINITY, f64::NAN];
    emit_text("writer-reals", &numbers.map(real).join("|"));
    let words = ["it's", "é", "\u{ffff}", "\u{10000}", "🚀", "\u{10ffff}", "é🚀中", "a'b\\🚀\n\u{7f}"];
    emit_text("writer-strings", &words.map(string).join("|"));

    let mut writer = Writer::new();
    let vertex = [Param::Str("".into()), Param::Ref(4)];
    let distinct = writer.add_distinct("VERTEX_POINT", &vertex);
    let shared = writer.add("VERTEX_POINT", &vertex);
    let repeated = writer.add("VERTEX_POINT", &vertex);
    let mut parts = [("SI_UNIT", vec![Param::Enum("MILLI".into()), Param::Enum("METRE".into())]),
        ("NAMED_UNIT", vec![Param::Derived]), ("LENGTH_UNIT", vec![])];
    let unit = writer.add_complex(&parts);
    parts.reverse();
    let same_unit = writer.add_complex(&parts);
    let point = writer.add("CARTESIAN_POINT", &[Param::Str("a'b\\é🚀中".into()),
        Param::List(vec![Param::Real(1.0), Param::Real(1e-6), Param::Real(-2.5e20)])]);
    let example = [Param::Int(i64::MIN), Param::Ref(u64::MAX), Param::Binary("0F".into()), Param::Null,
        Param::Typed("LENGTH_MEASURE".into(), vec![Param::List(vec![Param::Real(f64::NAN),
            Param::Real(f64::INFINITY), Param::Real(f64::NEG_INFINITY)])])];
    let values = writer.add("EXAMPLE", &example);
    let same_values = writer.add("EXAMPLE", &example);
    let file = writer.file("é🚀.stp", "AUTOMOTIVE_DESIGN");
    let parsed = p21::parse(&file)?;
    emit("writer-instances", &[distinct as f64, shared as f64, repeated as f64, unit as f64, same_unit as f64,
        point as f64, values as f64, same_values as f64, writer.len() as f64, writer.non_finite() as f64,
        parsed.entities.len() as f64]);
    emit_text("writer-file", &file);
    Ok(())
}

pub(super) fn written_curve(curve: &Curve) -> Result<Arc<Curve>, Box<dyn StdError>> {
    let mut writer = Writer::new();
    let id = GeomWriter::new(&mut writer).curve(curve);
    let exchange = p21::parse(&writer.file("curve.stp", "AUTOMOTIVE_DESIGN"))?;
    // Reading geometry from another unit context can renormalize a placement direction.
    Ok(Reader::new(&exchange, Units::default()).curve(id)?)
}

pub(super) fn written_surface(surface: &Surface) -> Result<Arc<Surface>, Box<dyn StdError>> {
    let mut writer = Writer::new();
    let id = GeomWriter::new(&mut writer).surface(surface);
    let exchange = p21::parse(&writer.file("surface.stp", "AUTOMOTIVE_DESIGN"))?;
    Ok(Reader::new(&exchange, Units::default()).surface(id)?)
}

pub fn run() -> Result<(), Box<dyn StdError>> {
    write_exchange()?;
    unit_contexts()?;
    analytic_records::run()?;
    let exchange = p21::parse(SIMPLE)?;
    let point = exchange.get(1).ok_or("point")?;
    let list = point.params()[1].as_list().ok_or("coordinates")?;
    let x = exchange.get(3).ok_or("values")?.params();
    let mut values = vec![
        exchange.entities.len() as f64,
        exchange.schemas.len() as f64,
        exchange.originating_system.len() as f64,
        exchange.get(2).ok_or("unit")?.records.len() as f64,
        x[4].as_f64().ok_or("typed measure")?,
    ];
    values.extend(list.iter().filter_map(Param::as_f64));
    values.extend(x[1].as_str().ok_or("Unicode text")?.chars().map(|c| c as u32 as f64));
    emit("simple", &values);

    let broken = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''), '2;1');1');\n\nFILE_NAME('','',(''),(''),'','sys','');\n\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n#1=A();\nENDSEC;\nEND-ISO-10303-21;";
    let recovered = p21::parse(broken)?;
    let line_of = |text: &str| match p21::parse(text) {
        Err(Error::Syntax { line, .. }) => line as f64,
        _ => 0.0,
    };
    let bad = "BAD;\n".repeat(100_000);
    emit("headers", &[
        recovered.entities.len() as f64,
        recovered.schemas.len() as f64,
        recovered.originating_system.len() as f64,
        line_of("ISO-10303-21;\nHEADER;\nBAD;\nDATA;\n#1=A();\nENDSEC;\nEND-ISO-10303-21;"),
        line_of(&format!("ISO-10303-21;\nHEADER;\n{bad}DATA;\n#1=A();\nENDSEC;\nEND-ISO-10303-21;")),
    ]);

    let short = p21::parse(&data("#1=CRTPNT('',(0.,1.,2.));#2=PLYLP('',(#1));#3=SOME_SHRT('');#4=VRTPNT('',#1);#5=FCBND('',#2,.T.);"))?;
    let names = ["CARTESIAN_POINT", "POLY_LOOP", "SOME_SHRT", "VERTEX_POINT", "FACE_BOUND"];
    emit("short-names", &names.iter().enumerate().map(|(i, name)| {
        f64::from(short.get((i + 1) as u64).is_some_and(|entity| entity.name() == *name))
    }).collect::<Vec<_>>());
    let bad_numbers = ["#=A();", "#99999999999999999999999=A();", "#1=A(1e999999.);",
        "#1=A(.);", "#1=A(+.);", "#1=A(-.E3);", "#1=A(99999999999999999999);"];
    let count = bad_numbers.iter().filter(|body| p21::parse(&data(body)).is_err()).count();
    let duplicate = p21::parse(&format!("\u{feff}{}", data("#1=A(1.E999999);#1=B();")))?;
    emit("validation", &[
        count as f64, duplicate.duplicates.len() as f64,
        duplicate.entities.len() as f64,
        f64::from(duplicate.get(1).ok_or("duplicate")?.params()[0].as_f64().is_none()),
    ]);

    let sequence = p21::parse(&data(r"#1=A('\X\E9','a\X2\00E900E8\X0\b','\X2\5706\X0\\X2\89D2\X0\20','\X4\0001F600\X0\\X2\00E9\X0\\S\a','\S\é');"))?;
    let lengths = sequence.get(1).ok_or("escapes")?.params().iter()
        .map(|p| p.as_str().unwrap_or("").chars().count() as f64).collect::<Vec<_>>();
    emit("unicode", &lengths);

    let step = p21::parse(ANALYTIC)?;
    let imperial = units::context(&step, 9);
    let metric = units::context(&step, 10);
    let absent = units::context(&step, 999);
    emit("units", &[
        imperial.units.len, imperial.units.ang, imperial.uncertainty.ok_or("uncertainty")?,
        metric.units.len, metric.units.ang, f64::from(metric.uncertainty.is_some()),
        absent.units.len, absent.units.ang,
    ]);
    let mut reader = Reader::new(&step, metric.units);
    for id in [23, 24, 25, 47] {
        let frame = reader.frame(id)?;
        emit(&format!("frame-{id}"), &[
            frame.origin[0], frame.origin[1], frame.origin[2],
            frame.ref_direction[0], frame.ref_direction[1], frame.ref_direction[2],
            frame.axis[0], frame.axis[1], frame.axis[2],
        ]);
    }
    for (id, ts) in [(30, [0., 0.3, 2.]), (31, [0., 0.3, FRAC_PI_2]), (32, [0., 0.3, FRAC_PI_2]),
        (33, [0., 0.3, 1.]), (34, [0., 0.3, 2.])] {
        let curve = reader.curve(id)?;
        let written = written_curve(&curve)?;
        for (key, source) in [(format!("curve-{id}"), curve), (format!("written-curve-{id}"), written)] {
            let mut values = Vec::new();
            for t in ts {
                values.push(t);
                values.extend(source.point(t).ok_or("analytic curve point")?);
            }
            emit(&key, &values);
        }
    }
    for (id, uv) in [(35, [2., 3.]), (36, [FRAC_PI_2, 7.]), (37, [0., 2.]), (38, [PI, 0.]), (39, [FRAC_PI_2, PI])] {
        let surface = reader.surface(id)?;
        let p = surface.point(uv[0], uv[1]).ok_or("analytic surface point")?;
        emit(&format!("surface-{id}"), &[uv[0], uv[1], p[0], p[1], p[2]]);
        let p = written_surface(&surface)?.point(uv[0], uv[1]).ok_or("written analytic surface point")?;
        emit(&format!("written-surface-{id}"), &[uv[0], uv[1], p[0], p[1], p[2]]);
    }
    let mut reader_inches = Reader::new(&step, imperial.units);
    let line = reader_inches.curve(41)?.point(1.).ok_or("imperial line")?;
    let cone = reader_inches.surface(40)?.point(0., 25.4).ok_or("imperial cone")?;
    emit("imperial", &[line[0], line[1], line[2], cone[0], cone[1], cone[2]]);
    emit("geometry-errors", &[
        f64::from(reader.direction(42).is_err()), f64::from(reader.surface(43).is_err()),
        f64::from(reader.curve(44).is_err()), f64::from(reader.curve(45).is_err()),
    ]);
    for (name, text) in [("closed-spline-cylinder", CLOSED_SPLINE_CYLINDER), ("assembly-extract", ASSEMBLY_EXTRACT)] {
        let exchange = p21::parse(text)?;
        emit(name, &[
            exchange.entities.len() as f64,
            exchange.duplicates.len() as f64,
            exchange.entities.values().filter(|entity| entity.is_complex()).count() as f64,
            *exchange.entities.keys().last().ok_or("last entity")? as f64,
        ]);
    }
    Ok(())
}
