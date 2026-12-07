using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepGeometricValidationComparisonTests
{
    [Test]
    public async Task Should_compare_the_local_body_read_from_an_actual_part21_exchange()
    {
        var box = BrepPrimitives.CreateBox(default, 1, 2, 3);
        var part = new StepAssemblyProduct("validation specimen", [new StepPartBody(BrepConverter.ToRecord(box), "box")]);
        var export = StepAssemblyWriter.Write([part], 0);
        var exchange = AttachValidationProperties(export, (last, shape, context) => FormattableString.Invariant($"""
            #{last + 1}=PROPERTY_DEFINITION('geometric validation property','',#{shape});
            #{last + 2}=REPRESENTATION('',(#{last + 3}),#{context});
            #{last + 3}=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(7.),#{last + 4});
            #{last + 4}=DERIVED_UNIT((#{last + 5}));
            #{last + 5}=DERIVED_UNIT_ELEMENT(#{last + 6},3.);
            #{last + 6}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
            #{last + 7}=PROPERTY_DEFINITION_REPRESENTATION(#{last + 1},#{last + 2});
            """));
        var import = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(import.Bodies.Length).IsEqualTo(1);
        await Assert.That(import.Failures.IsEmpty).IsTrue();
        var diagnosis = StepGeometryReader.CheckGeometricValidation(StepProductStructure.Read(exchange), import).Single();
        await Assert.That(diagnosis.Status).IsEqualTo(StepGeometricValidationStatus.Difference);
        await Assert.That(((StepGeometricQuantity.Volume)diagnosis.Measured!).Value).IsEqualTo(6).Within(1e-8);
    }

    [Test]
    public async Task Should_separate_an_independent_sheet_from_the_cavity_solid_in_a_single_part()
    {
        var fixture = StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_voids.stp")));
        var solid = new StepGeometryReader(fixture).ReadSolid(50);
        var patch = new BSplineSurface(1, 1, [new(20, 10, 0), new(20, 13, 0), new(22, 10, 0), new(22, 13, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(patch));
        var export = StepAssemblyWriter.Write([new StepAssemblyProduct("mixed test part",
            [new StepPartBody(solid, "one cavity"), new StepPartBody(sheet, "sheet")])], 0);
        var exchange = AttachValidationProperties(export, (last, shape, context) => FormattableString.Invariant($"""
            #{last + 1}=PROPERTY_DEFINITION('geometric validation property','',#{shape});
            #{last + 2}=REPRESENTATION('',(#{last + 3},#{last + 4},#{last + 5},#{last + 6},#{last + 7},#{last + 8}),#{context});
            #{last + 3}=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(991.),#{last + 9});
            #{last + 4}=MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(620.),#{last + 10});
            #{last + 5}=MEASURE_REPRESENTATION_ITEM('wetted area measure',AREA_MEASURE(1.),#{last + 10});
            #{last + 6}=MEASURE_REPRESENTATION_ITEM('independent surface area measure',AREA_MEASURE(7.),#{last + 10});
            #{last + 7}=CARTESIAN_POINT('centre point',(5.,5.,5.));
            #{last + 8}=CARTESIAN_POINT('surface centre point',(21.,12.5,0.));
            #{last + 9}=DERIVED_UNIT((#{last + 11}));
            #{last + 10}=DERIVED_UNIT((#{last + 12}));
            #{last + 11}=DERIVED_UNIT_ELEMENT(#{last + 13},3.);
            #{last + 12}=DERIVED_UNIT_ELEMENT(#{last + 13},2.);
            #{last + 13}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
            #{last + 14}=PROPERTY_DEFINITION_REPRESENTATION(#{last + 1},#{last + 2});
            """));
        var import = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(import.Bodies.Length).IsEqualTo(2);
        await Assert.That(import.Failures.IsEmpty).IsTrue();
        var issues = StepGeometryReader.CheckGeometricValidation(StepProductStructure.Read(exchange), import);
        await Assert.That(issues.Length).IsEqualTo(4);
        await Assert.That(issues.All(issue => issue.Status == StepGeometricValidationStatus.Difference)).IsTrue();
        await Assert.That(issues.Select(issue => issue.Measured).OfType<StepGeometricQuantity.Volume>().Single().Value).IsEqualTo(992).Within(1e-8);
        await Assert.That(issues.Select(issue => issue.Measured).OfType<StepGeometricQuantity.Area>().Single().Value).IsEqualTo(624).Within(1e-8);
        await Assert.That(issues.Select(issue => issue.Measured).OfType<StepGeometricQuantity.SheetArea>().Single().Value).IsEqualTo(6).Within(1e-8);
        var centre = issues.Select(issue => issue.Measured).OfType<StepGeometricQuantity.SheetCentre>().Single().Value;
        await Assert.That(centre.X).IsEqualTo(21).Within(1e-8);
        await Assert.That(centre.Y).IsEqualTo(11.5).Within(1e-8);
        await Assert.That(centre.Z).IsEqualTo(0).Within(1e-8);
    }

    [Test]
    public async Task Should_compare_the_part_totals_and_its_volume_weighted_centre()
    {
        var structure = Parse();
        var first = BrepPrimitives.CreateBox(default, 1, 1, 1);
        var second = BrepPrimitives.CreateBox(default, 3, 1, 1).Translate(new(1, 0, 0));
        var diagnosis = StepGeometryReader.CheckGeometricValidation(structure, new([Local(20, first), Local(22, second)], []));

        await Assert.That(diagnosis.Length).IsEqualTo(2);
        await Assert.That(diagnosis.All(issue => issue.Status == StepGeometricValidationStatus.Difference &&
            issue.Property.ProductDefinitionId == 12)).IsTrue();
        await Assert.That(((StepGeometricQuantity.Volume)diagnosis[0].Measured!).Value).IsEqualTo(4).Within(1e-9);
        var centre = ((StepGeometricQuantity.Centre)diagnosis[1].Measured!).Value;
        await Assert.That(centre.X).IsEqualTo(2).Within(1e-9);
        await Assert.That(centre.Y).IsEqualTo(.5).Within(1e-9);
        await Assert.That(centre.Z).IsEqualTo(.5).Within(1e-9);
    }

    [Test]
    public async Task Should_report_an_unimported_body_or_a_solid_imported_as_open()
    {
        var structure = Parse();
        var box = BrepPrimitives.CreateBox(default, 1, 1, 1);
        var missing = StepGeometryReader.CheckGeometricValidation(structure, new([Local(20, box)], []));
        await Assert.That(missing.Length).IsEqualTo(3);
        await Assert.That(missing.All(issue => issue.Status == StepGeometricValidationStatus.MissingBody)).IsTrue();

        var open = StepGeometryReader.CheckGeometricValidation(structure,
            new([Local(20, box), Local(22, box.RemoveFaces([new(0)]))], []));
        await Assert.That(open.Length).IsEqualTo(3);
        await Assert.That(open.All(issue => issue.Status == StepGeometricValidationStatus.OpenSolid)).IsTrue();
    }

    private static StepImportedBody Local(ulong id, Brep body) =>
        new(id, id, 5, "", "bracket", BrepConverter.ToRecord(body), [], .001, []);

    private static StepExchange AttachValidationProperties(StepAssemblyExport export, Func<ulong, ulong, ulong, string> write)
    {
        var original = StepPart21.Parse(export.Text);
        var assignment = original.Entities.Values.Single(entity => entity.Name == "SHAPE_DEFINITION_REPRESENTATION" &&
            entity.Parameters[1] is StepParameter.Reference reference && reference.Id == export.RootShapeRepresentationId);
        var shape = ((StepParameter.Reference)assignment.Parameters[0]).Id;
        var context = ((StepParameter.Reference)original.Entities[export.RootShapeRepresentationId].Parameters[2]).Id;
        var properties = write(original.Entities.Keys.Max(), shape, context);
        return StepPart21.Parse(export.Text.Insert(export.Text.LastIndexOf("ENDSEC;", StringComparison.Ordinal), properties));
    }

    private static StepProductStructure Parse() => StepProductStructure.Read(StepPart21.Parse("""
        ISO-10303-21;HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;
        #1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
        #5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('','3D'));
        #10=PRODUCT('bracket','bracket','',());
        #11=PRODUCT_DEFINITION_FORMATION('','',#10);
        #12=PRODUCT_DEFINITION('design','',#11,$);
        #13=PRODUCT_DEFINITION_SHAPE('','',#12);
        #20=MANIFOLD_SOLID_BREP('',#21);
        #21=CLOSED_SHELL('',());
        #22=MANIFOLD_SOLID_BREP('',#23);
        #23=CLOSED_SHELL('',());
        #30=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#20,#22),#5);
        #31=SHAPE_DEFINITION_REPRESENTATION(#13,#30);
        #100=PROPERTY_DEFINITION('geometric validation property','',#13);
        #101=REPRESENTATION('',(#102,#105,#106),#5);
        #102=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(5.),#103);
        #103=DERIVED_UNIT((#104));
        #104=DERIVED_UNIT_ELEMENT(#1,3.);
        #105=CARTESIAN_POINT('centre point',(2.,3.5,.5));
        #106=MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(20.),#107);
        #107=DERIVED_UNIT((#108));
        #108=DERIVED_UNIT_ELEMENT(#1,2.);
        #199=PROPERTY_DEFINITION_REPRESENTATION(#100,#101);
        ENDSEC;END-ISO-10303-21;
        """));
}
