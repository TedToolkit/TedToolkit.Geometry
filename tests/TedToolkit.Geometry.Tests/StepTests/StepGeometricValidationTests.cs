using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepGeometricValidationTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_read_the_six_geometric_figures_in_part_units(bool inches)
    {
        var figures = StepGeometricValidation.ReadStated(Parse(inches, """
            #100=PROPERTY_DEFINITION(' geometric VALIDATION property ','',#13);
            #101=REPRESENTATION('',(#102,#105,#106,#109,#110,#111,#102),#5);
            #102=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(2.5),#103);
            #103=DERIVED_UNIT((#104));
            #104=DERIVED_UNIT_ELEMENT(#1,3.);
            #105=CARTESIAN_POINT('centre point',(1.,2.,3.));
            #106=MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(4.),#107);
            #107=(AREA_UNIT() DERIVED_UNIT((#108)));
            #108=DERIVED_UNIT_ELEMENT(#1,2.);
            #109=MEASURE_REPRESENTATION_ITEM('wetted area measure',AREA_MEASURE(5.),#107);
            #110=MEASURE_REPRESENTATION_ITEM('independent surface area measure',AREA_MEASURE(6.),#107);
            #111=CARTESIAN_POINT('surface centre point',(4.,5.,6.));
            #199=PROPERTY_DEFINITION_REPRESENTATION(#100,#101);
            """));

        var length = inches ? 25.4 : 1;
        var area = length * length;
        await Assert.That(figures.Length).IsEqualTo(6);
        await Assert.That(figures.All(figure => figure.PropertyId == 100 && figure.ProductDefinitionId == 12)).IsTrue();
        await Assert.That(((StepGeometricQuantity.Volume)figures[0].Quantity).Value).IsEqualTo(2.5 * area * length).Within(1e-9);
        await Assert.That(((StepGeometricQuantity.Centre)figures[1].Quantity).Value).IsEqualTo(new Coordinate3(length, 2 * length, 3 * length));
        await Assert.That(((StepGeometricQuantity.Area)figures[2].Quantity).Value).IsEqualTo(4 * area).Within(1e-9);
        await Assert.That(((StepGeometricQuantity.WettedArea)figures[3].Quantity).Value).IsEqualTo(5 * area).Within(1e-9);
        await Assert.That(((StepGeometricQuantity.SheetArea)figures[4].Quantity).Value).IsEqualTo(6 * area).Within(1e-9);
        await Assert.That(((StepGeometricQuantity.SheetCentre)figures[5].Quantity).Value)
            .IsEqualTo(new Coordinate3(4 * length, 5 * length, 6 * length));
    }

    [Test]
    public async Task Should_read_a_complex_measure_and_skip_unrelated_owners_and_dimensions()
    {
        var figures = StepGeometricValidation.ReadStated(Parse(false, """
            #100=PROPERTY_DEFINITION('geometric validation property','',#13);
            #101=REPRESENTATION('',(#102,#105,#106,#107),#5);
            #102=(MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(VOLUME_MEASURE(7.),#103) REPRESENTATION_ITEM(' Volume Measure '));
            #103=DERIVED_UNIT((#104));
            #104=DERIVED_UNIT_ELEMENT(#1,3.);
            #105=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(8.),#110);
            #106=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(9.),$);
            #107=CARTESIAN_POINT('origin',(1.,2.,3.));
            #110=DERIVED_UNIT((#111));
            #111=DERIVED_UNIT_ELEMENT(#1,2.);
            #150=SHAPE_ASPECT('','',#13,.F.);
            #151=PROPERTY_DEFINITION('geometric validation property','',#150);
            #152=PROPERTY_DEFINITION_REPRESENTATION(#151,#101);
            #160=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#12,#12,$);
            #161=PRODUCT_DEFINITION_SHAPE('','',#160);
            #162=PROPERTY_DEFINITION('geometric validation property','',#161);
            #163=PROPERTY_DEFINITION_REPRESENTATION(#162,#101);
            #199=PROPERTY_DEFINITION_REPRESENTATION(#100,#101);
            """));

        await Assert.That(figures.Single()).IsEqualTo(new StepGeometricValidationProperty(100, 12, new StepGeometricQuantity.Volume(7)));
    }

    private static StepExchange Parse(bool inches, string properties)
    {
        const string mm = "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))";
        var units = inches
            ? $"#1=(CONVERSION_BASED_UNIT('INCH',#2) LENGTH_UNIT() NAMED_UNIT(*)); #2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#3); #3={mm};"
            : $"#1={mm};";
        return StepPart21.Parse($"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;
            {units}
            #5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('','3D'));
            #10=PRODUCT('bracket','bracket','',());
            #11=PRODUCT_DEFINITION_FORMATION('','',#10);
            #12=PRODUCT_DEFINITION('design','',#11,$);
            #13=PRODUCT_DEFINITION_SHAPE('','',#12);
            {properties}
            ENDSEC;END-ISO-10303-21;
            """);
    }
}
