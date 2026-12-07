use solidcore_record::step::{model::Model, p21};
use std::error::Error;
use step_export::validate::validate;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, data) in [
        ("missing-product-context", "#1=PRODUCT('p','p','',(#9));"),
        ("nested-and-repeated", "#18=OUTER((WRAP((#8,#3)),#8),'#77');#3=(A(#18)B(TYPE(#5),#18));"),
        ("forward-and-self", "#2=FIRST(#18,#2);#18=SECOND(#2);"),
        ("across-sections", "#1=FIRST(#2);ENDSEC;DATA;#2=SECOND(#1);"),
        ("first-definition", "#1=A(#8);#1=A(#9);#2=B(#1);"),
        ("full-width-ids", "#18446744073709551615=A(#18446744073709551614);"),
    ] {
        let exchange = p21::parse(&format!(
            "ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;{data}ENDSEC;END-ISO-10303-21;"
        ))?;
        let missing = validate(&exchange, &Model::default());
        print!("{name}\t{}", missing.len());
        for issue in missing {
            let owner = issue.step_id.ok_or("reference has no source instance")?;
            let target: u64 = issue.message.strip_prefix("dangling reference #").ok_or("unexpected validation issue")?.parse()?;
            // Separate words preserve all 64 bits in the numeric JSON capture.
            print!("\t{}\t{}\t{}\t{}", owner >> 32, owner as u32, target >> 32, target as u32);
        }
        println!();
    }
    Ok(())
}
