// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inline configurations and expected outputs in solidcore-step/src/material_tests.rs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepMaterialParityTests
{
    private const string KilogramsPerCubicMeter = """
        #60=DERIVED_UNIT((#61,#62));
        #61=DERIVED_UNIT_ELEMENT(#2,1.);
        #62=DERIVED_UNIT_ELEMENT(#3,-3.);
        """;

    private const double ImperialDensity = 2.0 * 453.6 / (2.54 * 2.54 * 2.54);

    [Test]
    public async Task Should_read_a_parts_material_and_density_in_grams_per_cubic_centimeter()
    {
        var material = StepGeometryReader.ReadMaterials(Part(Material(100, "#12", "S235JR", "Steel", "7850.", "#60") +
            KilogramsPerCubicMeter)).Single();
        await Assert.That(material.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(material.Name).IsEqualTo("Steel");
        await Assert.That(material.DensityGramsPerCubicCentimeter).IsEqualTo(7.85);
    }

    [Test]
    public async Task Should_convert_a_part_shapes_density_from_pounds_per_cubic_inch()
    {
        var material = StepGeometryReader.ReadMaterials(Part(Material(100, "#13", "AMS4928", "Titanium 6-4", "2.0", "#60") +
            ImperialUnits())).Single();
        await Assert.That(material.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(material.Name).IsEqualTo("Titanium 6-4");
        await Assert.That(material.DensityGramsPerCubicCentimeter.GetValueOrDefault()).IsEqualTo(ImperialDensity).Within(1e-12 * ImperialDensity);
    }

    [Test]
    public async Task Should_apply_a_shape_aspect_material_only_to_its_listed_solids()
    {
        const string aspect = """
            #40=SHAPE_ASPECT('Pin','',#13,.F.);
            #41=PROPERTY_DEFINITION('','',#40);
            #42=SHAPE_REPRESENTATION('',(#22),#5);
            #43=SHAPE_DEFINITION_REPRESENTATION(#41,#42);
            """;
        var material = StepGeometryReader.ReadMaterials(Part(aspect + Material(100, "#40", "Brass", "", "8500.", "#60") +
            KilogramsPerCubicMeter)).Single();
        var target = (StepMaterialTarget.Items)material.Target;
        await Assert.That(target.ProductDefinitionId).IsEqualTo(12UL);
        await Assert.That(target.ItemIds.Length).IsEqualTo(1);
        await Assert.That(target.ItemIds[0]).IsEqualTo(22UL);
        await Assert.That(material.Name).IsEqualTo("Brass");
        await Assert.That(material.DensityGramsPerCubicCentimeter).IsEqualTo(8.5);
    }

    [Test]
    public async Task Should_preserve_partial_materials_and_skip_unrelated_properties_and_mass_values()
    {
        const string nameOnly = """
            #100=PROPERTY_DEFINITION('material property','material name',#12);
            #101=DESCRIPTIVE_REPRESENTATION_ITEM('Oak','Oak');
            #102=REPRESENTATION('material name',(#101),#5);
            #103=PROPERTY_DEFINITION_REPRESENTATION(#100,#102);
            """;
        var named = StepGeometryReader.ReadMaterials(Part(nameOnly)).Single();
        await Assert.That(named.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(named.Name).IsEqualTo("Oak");
        await Assert.That(named.DensityGramsPerCubicCentimeter).IsNull();

        const string mass = """
            #100=PROPERTY_DEFINITION('material property','density',#12);
            #101=MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE(7.85),#2);
            #102=REPRESENTATION('density',(#101),#5);
            #103=PROPERTY_DEFINITION_REPRESENTATION(#100,#102);
            """;
        await Assert.That(StepGeometryReader.ReadMaterials(Part(mass)).Length).IsEqualTo(0);
        var unrelated = Material(100, "#12", "Steel", "Steel", "7850.", "#60")
            .Replace("'material property'", "'general property'", StringComparison.Ordinal);
        await Assert.That(StepGeometryReader.ReadMaterials(Part(unrelated + KilogramsPerCubicMeter)).Length).IsEqualTo(0);

        const string occurrence = """
            #50=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','1','',#12,#12,$);
            #51=PRODUCT_DEFINITION_SHAPE('','',#50);
            """;
        await Assert.That(StepGeometryReader.ReadMaterials(Part(occurrence +
            Material(100, "#51", "Steel", "Steel", "7850.", "#60") + KilogramsPerCubicMeter)).Length).IsEqualTo(0);

        const string densityOnly = """
            #100=PROPERTY_DEFINITION('material property','density',#12);
            #101=MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE(2700.),#60);
            #102=REPRESENTATION('density',(#101),#5);
            #103=PROPERTY_DEFINITION_REPRESENTATION(#100,#102);
            """;
        var dense = StepGeometryReader.ReadMaterials(Part(densityOnly + KilogramsPerCubicMeter)).Single();
        await Assert.That(dense.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(dense.Name).IsNull();
        await Assert.That(dense.DensityGramsPerCubicCentimeter).IsEqualTo(2.7);
    }

    [Test]
    public async Task Should_resolve_a_complex_mass_conversion_from_its_measure_record()
    {
        const string pounds = """
            (MASS_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM()
             MEASURE_WITH_UNIT(MASS_MEASURE(4.536E-1),#2) REPRESENTATION_ITEM('pound'))
            """;
        var material = StepGeometryReader.ReadMaterials(Part(Material(100, "#12", "AMS4928", "Titanium 6-4", "2.0", "#60") +
            ImperialUnits(pounds: pounds))).Single();
        await Assert.That(material.DensityGramsPerCubicCentimeter.GetValueOrDefault()).IsEqualTo(ImperialDensity).Within(1e-12 * ImperialDensity);
    }

    [Test]
    public async Task Should_resolve_a_complex_length_conversion_from_its_measure_record()
    {
        const string inches = "(LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(LENGTH_MEASURE(2.54E1),#1))";
        var material = StepGeometryReader.ReadMaterials(Part(Material(100, "#12", "AMS4928", "Titanium 6-4", "2.0", "#60") +
            ImperialUnits(inches: inches))).Single();
        await Assert.That(material.DensityGramsPerCubicCentimeter.GetValueOrDefault()).IsEqualTo(ImperialDensity).Within(1e-12 * ImperialDensity);
    }

    [Test]
    [Arguments("#70=(CONTEXT_DEPENDENT_UNIT('block') LENGTH_UNIT() NAMED_UNIT(#69));")]
    [Arguments("#71=(CONTEXT_DEPENDENT_UNIT('block') LENGTH_UNIT() NAMED_UNIT(#69));" +
        "#72=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.),#71);" +
        "#70=(CONVERSION_BASED_UNIT('two blocks',#72) LENGTH_UNIT() NAMED_UNIT(#69));")]
    [Arguments("#70=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.));")]
    public async Task Should_preserve_a_material_name_when_the_density_length_is_unreadable(string length)
    {
        var units = $"""
            #60=DERIVED_UNIT((#61,#62));
            #61=DERIVED_UNIT_ELEMENT(#2,1.);
            #62=DERIVED_UNIT_ELEMENT(#70,-3.);
            #69=DIMENSIONAL_EXPONENTS(1.E0,0.E0,0.E0,0.E0,0.E0,0.E0,0.E0);
            {length}
            """;
        var material = StepGeometryReader.ReadMaterials(Part(Material(100, "#12", "Steel", "Steel", "1.", "#60") + units)).Single();
        await Assert.That(material.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(material.Name).IsEqualTo("Steel");
        await Assert.That(material.DensityGramsPerCubicCentimeter).IsNull();
    }

    [Test]
    public async Task Should_take_the_first_usable_name_and_density_independently_in_property_link_order()
    {
        var later = Material(200, "#13", "Late", "Later", "8200.", "#60");
        var earlier = Material(100, "#12", "S235JR", "Steel", "-2.", "#60");
        var middle = Material(150, "#12", "Brass", "", "7850.", "#60");
        var material = StepGeometryReader.ReadMaterials(Part(later + earlier + middle + KilogramsPerCubicMeter)).Single();
        await Assert.That(material.Target).IsEqualTo(new StepMaterialTarget.Definition(12));
        await Assert.That(material.Name).IsEqualTo("Steel");
        await Assert.That(material.DensityGramsPerCubicCentimeter).IsEqualTo(7.85);
    }

    private static StepExchange Part(string entities) => StepPart21.Parse($"""
        ISO-10303-21;
        HEADER;
        FILE_DESCRIPTION((''),'2;1');
        FILE_NAME('t','',(''),(''),'','','');
        FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
        ENDSEC;
        DATA;
        #1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
        #2=(MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.));
        #3=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));
        #5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('','3D'));
        #10=PRODUCT('plate','plate','',());
        #11=PRODUCT_DEFINITION_FORMATION('','',#10);
        #12=PRODUCT_DEFINITION('design','',#11,$);
        #13=PRODUCT_DEFINITION_SHAPE('','',#12);
        #20=MANIFOLD_SOLID_BREP('',#21);
        #21=CLOSED_SHELL('',());
        #22=MANIFOLD_SOLID_BREP('',#23);
        #23=CLOSED_SHELL('',());
        #30=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#20,#22),#5);
        #31=SHAPE_DEFINITION_REPRESENTATION(#13,#30);
        {entities}
        ENDSEC;
        END-ISO-10303-21;
        """);

    private static string Material(int first, string target, string id, string name, string value, string unit) => $"""
        #{first}=PROPERTY_DEFINITION('material property','material name',{target});
        #{first + 1}=DESCRIPTIVE_REPRESENTATION_ITEM('{id}','{name}');
        #{first + 2}=REPRESENTATION('material name',(#{first + 1}),#5);
        #{first + 3}=PROPERTY_DEFINITION_REPRESENTATION(#{first},#{first + 2});
        #{first + 4}=PROPERTY_DEFINITION('material property','density',{target});
        #{first + 5}=MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE({value}),{unit});
        #{first + 6}=REPRESENTATION('density',(#{first + 5}),#5);
        #{first + 7}=PROPERTY_DEFINITION_REPRESENTATION(#{first + 4},#{first + 6});
        """;

    private static string ImperialUnits(string pounds = "MASS_MEASURE_WITH_UNIT(MASS_MEASURE(4.536E-1),#2)",
        string inches = "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.54E1),#1)") => $"""
        #60=DERIVED_UNIT((#61,#62));
        #61=DERIVED_UNIT_ELEMENT(#65,1.);
        #62=DERIVED_UNIT_ELEMENT(#68,-3.);
        #63=DIMENSIONAL_EXPONENTS(0.E0,1.E0,0.E0,0.E0,0.E0,0.E0);
        #64={pounds};
        #65=(CONVERSION_BASED_UNIT('POUND',#64) MASS_UNIT() NAMED_UNIT(#63));
        #66=DIMENSIONAL_EXPONENTS(1.E0,0.E0,0.E0,0.E0,0.E0,0.E0,0.E0);
        #67={inches};
        #68=(CONVERSION_BASED_UNIT('INCH',#67) LENGTH_UNIT() NAMED_UNIT(#66));
        """;
}
