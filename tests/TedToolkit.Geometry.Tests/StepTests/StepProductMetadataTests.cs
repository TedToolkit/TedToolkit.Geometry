// Adapts SolidCraft's kernel-solidcore/src/step_out.rs metadata roundtrip tests and
// step_in/tests.rs product metadata, identifier, and placeholder cases.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepProductMetadataTests
{
    [Test]
    public async Task Should_write_and_import_a_single_parts_identifiers()
    {
        var exchange = StepPart21.Parse(StepPartWriter.Write([Box("P")],
            new StepHeader { FileName = "P.step", PartNumber = "PN-P-001", Revision = "B" }).Text);
        var structure = StepProductStructure.Read(exchange);
        var rootId = structure.Roots.Single();
        await AssertAuthoredIdentifiers(structure, rootId, "PN-P-001", "B");
        await AssertIdentifiers(structure.Definitions[rootId], "PN-P-001", "B");
        await Assert.That(exchange.Entities[structure.Definitions[rootId].ProductId].Parameters[1]).IsEqualTo(new Text("P"));
        await Assert.That(exchange.Header.FileName).IsEqualTo("P.step");
        await Assert.That(exchange.Header.PartNumber).IsEqualTo("");
        await Assert.That(exchange.Header.Revision).IsEqualTo("");

        var imported = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var body = imported.Bodies.Single();
        await Assert.That(body.ProductName).IsEqualTo("P");
        await Assert.That(body.Name).IsEqualTo("P");
        await Assert.That(body.PartNumber).IsEqualTo("PN-P-001");
        await Assert.That(body.Revision).IsEqualTo("B");
    }

    [Test]
    [Arguments("BODY-1", "B", "BODY-1", "B")]
    [Arguments("Solid-42", "2", "Solid-42", "2")]
    [Arguments("AB\t12", "B\n2\r3", "AB\t12", "B\n2\r3")]
    [Arguments("", "", "", "")]
    [Arguments("UNKNOWN", "ANY", "", "")]
    public async Task Should_keep_authored_generated_names_and_whitespace_in_part_and_assembly(string partNumber,
        string revision, string expectedPartNumber, string expectedRevision)
    {
        var body = Box("Body 1");
        var header = new StepHeader { PartNumber = partNumber, Revision = revision };
        var part = StepProductStructure.Read(StepPart21.Parse(StepPartWriter.Write([body], header).Text));
        await AssertAuthoredIdentifiers(part, part.Roots.Single(), partNumber, revision);
        await AssertIdentifiers(part.Definitions[part.Roots.Single()], expectedPartNumber, expectedRevision);

        var root = new StepAssemblyProduct("Body 1", Children: [new(1, Transform3d.Identity, "child")]);
        var child = new StepAssemblyProduct("Body 1", [body]) { PartNumber = partNumber, Revision = revision };
        var assembly = StepProductStructure.Read(StepPart21.Parse(StepAssemblyWriter.Write([root, child], 0,
            new StepHeader { PartNumber = "Ignored", Revision = "Ignored" }).Text));
        var rootId = assembly.Roots.Single();
        var childId = assembly.Occurrences.Values.Single().ChildId;
        await AssertAuthoredIdentifiers(assembly, rootId, "", "");
        await AssertIdentifiers(assembly.Definitions[rootId], "", "");
        await AssertAuthoredIdentifiers(assembly, childId, partNumber, revision);
        await AssertIdentifiers(assembly.Definitions[childId], expectedPartNumber, expectedRevision);
        var imported = StepGeometryReader.ReadSolids(assembly.Exchange);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var importedBody = imported.Bodies.Single();
        await Assert.That(importedBody.PartNumber).IsEqualTo(expectedPartNumber);
        await Assert.That(importedBody.Revision).IsEqualTo(expectedRevision);
    }

    [Test]
    [Arguments("", "Part")]
    [Arguments("Body-1.step", "Body-1")]
    [Arguments("Bracket.step", "Bracket")]
    public async Task Should_only_take_the_explicit_part_number_when_exporting_a_named_file(string fileName, string displayName)
    {
        var body = Box("Body-1");
        foreach (var partNumber in new[] { "", "Part", "Bracket", "Body-1" })
        {
            var header = new StepHeader { FileName = fileName, PartNumber = partNumber };
            var structure = StepProductStructure.Read(StepPart21.Parse(StepPartWriter.Write([body], header).Text));
            var rootId = structure.Roots.Single();
            var product = structure.Definitions[rootId];
            await Assert.That(structure.Exchange.Entities[product.ProductId].Parameters[1]).IsEqualTo(new Text(displayName));
            await AssertAuthoredIdentifiers(structure, rootId, partNumber, "");
            await AssertIdentifiers(product, partNumber, "");
        }
    }

    [Test]
    public async Task Should_use_single_part_identifiers_for_faceted_export()
    {
        var faceted = StepFacetedBody.FromBrep(StepBrepExportModel.Create(Box("P").Record), "P");
        var exported = StepPartWriter.WriteFaceted(faceted.AsSpan(), header: new StepHeader
        {
            FileName = "Facet.step",
            PartNumber = "SHELL-4",
            Revision = "2",
        });
        var structure = StepProductStructure.Read(StepPart21.Parse(exported.Text));
        var rootId = structure.Roots.Single();
        await AssertAuthoredIdentifiers(structure, rootId, "SHELL-4", "2");
        await AssertIdentifiers(structure.Definitions[rootId], "SHELL-4", "2");
    }

    // Includes legacy generated identifiers, numeric identifiers, and the native cases where the view
    // ID does not supply metadata. Other identifiers are also tested against the generic-name predicate.
    [Test]
    [Arguments("PN-P-001", "design", "B", "PN-P-001", "B")]
    [Arguments("UNKNOWN", "UNKNOWN", "ANY", "", "")]
    [Arguments("", "design", "", "", "")]
    [Arguments("B", "design", "B", "B", "B")]
    [Arguments("1042", "design", "2", "1042", "2")]
    [Arguments("Body-1", "GEN-VIEW", "Solid-42", "", "")]
    [Arguments(" solid_(42) ", "design", "none", "", "")]
    [Arguments("body bracket", "design", "3-4", "body bracket", "3-4")]
    [Arguments("Bracket", "design", " STEP Processor 8 ", "Bracket", "")]
    [Arguments("STEP Translator 3", "design", "REV-A", "", "REV-A")]
    public async Task Should_read_usable_product_and_formation_identifiers(string productId, string viewId, string revision,
        string expectedPartNumber, string expectedRevision) =>
        await AssertIdentifiers(Read(productId, viewId, revision), expectedPartNumber, expectedRevision);

    [Test]
    public async Task Should_follow_identifier_property_aliases_and_keep_the_first_property_by_id()
    {
        const string properties = """
            #60=SHAPE_ASPECT('','',#54,.T.);
            #70=PROPERTY_DEFINITION(' Part No ','',#54);
            #71=DESCRIPTIVE_REPRESENTATION_ITEM('ignored','UNKNOWN');
            #72=REPRESENTATION('',(#71),#20);
            #73=PROPERTY_DEFINITION_REPRESENTATION(#70,#72);
            #74=PROPERTY_DEFINITION('PART_NUMBER','',#50);
            #75=DESCRIPTIVE_REPRESENTATION_ITEM('','Second property');
            #76=REPRESENTATION('',(#75),#20);
            #77=PROPERTY_DEFINITION_REPRESENTATION(#74,#76);
            #80=PROPERTY_DEFINITION(' Numer Rysunku ','',#60);
            #81=DESCRIPTIVE_REPRESENTATION_ITEM(' BODY-7 ','  ');
            #82=DESCRIPTIVE_REPRESENTATION_ITEM('','Later text');
            #83=REPRESENTATION('',(#999,#81,#82),#20);
            #84=PROPERTY_DEFINITION_REPRESENTATION(#80,#83);
            #90=PROPERTY_DEFINITION(' REV ','',#50);
            #91=REPRESENTATION_ITEM('Old revision');
            #92=REPRESENTATION('',(#91),#20);
            #93=PROPERTY_DEFINITION_REPRESENTATION(#90,#92);
            #94=REPRESENTATION_ITEM(' 2 ');
            #95=REPRESENTATION('',(#94),#20);
            #96=PROPERTY_DEFINITION_REPRESENTATION(#90,#95);
            """;
        await AssertIdentifiers(Read("PN-123", "design", "A", properties), "PN-123", "2");
        await AssertIdentifiers(Read("Body-1", "design", "A", properties), "BODY-7", "2");

        const string direct = """
            #70=PROPERTY_DEFINITION(' Part Number ','',#50);
            #71=DESCRIPTIVE_REPRESENTATION_ITEM('',' Shell-42 ');
            #72=REPRESENTATION('',(#71),#20);
            #73=PROPERTY_DEFINITION_REPRESENTATION(#70,#72);
            #74=PROPERTY_DEFINITION('revision','',#54);
            #75=DESCRIPTIVE_REPRESENTATION_ITEM('','Any');
            #76=REPRESENTATION('',(#75),#20);
            #77=PROPERTY_DEFINITION_REPRESENTATION(#74,#76);
            """;
        await AssertIdentifiers(Read("unknown", "ignored-view", " B ", direct), "Shell-42", "B");
    }

    [Test]
    public async Task Should_use_a_fallback_for_an_oversized_or_control_character_identifier()
    {
        const string drawingProperty = """
            #70=PROPERTY_DEFINITION('drawing_number','numer rysunku',#54);
            #71=REPRESENTATION('',(#72),#20);
            #72=DESCRIPTIVE_REPRESENTATION_ITEM('drawing_number','R-77');
            #73=PROPERTY_DEFINITION_REPRESENTATION(#70,#71);
            """;
        await AssertIdentifiers(Read(new string('x', 5000), "design", "2", drawingProperty), "R-77", "2");
        var atLimit = new string('é', 2048);
        await AssertIdentifiers(Read(atLimit, "design", atLimit, drawingProperty), atLimit, atLimit);
        var aboveLimit = atLimit + "é";
        await AssertIdentifiers(Read(aboveLimit, "design", aboveLimit, drawingProperty), "R-77", "");
        await AssertIdentifiers(Read(@"A\X2\0001\X0\B", "design", @"C\X2\007F\X0\D", drawingProperty), "R-77", "");
    }

    private static StepPartBody Box(string name) =>
        new(BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5)), name);

    private static StepProductDefinition Read(string productId, string viewId, string revision, string properties = "")
    {
        var text = $$"""
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION((''),'2;1');
            FILE_NAME('test.step','',(''),(''),'','','');
            FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
            ENDSEC;
            DATA;
            #8=PRODUCT_DEFINITION_CONTEXT('part definition',#9,'design');
            #9=APPLICATION_CONTEXT('');
            #20=REPRESENTATION_CONTEXT('','');
            #50=PRODUCT_DEFINITION('{{viewId}}','',#53,#8);
            #51=PRODUCT('{{productId}}','Bracket','',(#52));
            #52=PRODUCT_CONTEXT('',#9,'mechanical');
            #53=PRODUCT_DEFINITION_FORMATION('{{revision}}','',#51);
            #54=PRODUCT_DEFINITION_SHAPE('','',#50);
            {{properties}}
            ENDSEC;
            END-ISO-10303-21;
            """;
        return StepProductStructure.Read(StepPart21.Parse(text)).Definitions[50];
    }

    private static async Task AssertIdentifiers(StepProductDefinition definition, string partNumber, string revision)
    {
        await Assert.That(definition.PartNumber).IsEqualTo(partNumber);
        await Assert.That(definition.Revision).IsEqualTo(revision);
    }

    private static async Task AssertAuthoredIdentifiers(StepProductStructure structure, ulong definitionId, string partNumber, string revision)
    {
        var entities = structure.Exchange.Entities;
        var definition = structure.Definitions[definitionId];
        await Assert.That(entities[definition.ProductId].Parameters[0]).IsEqualTo(new Text(partNumber));
        await Assert.That(entities[definition.FormationId].Parameters[0]).IsEqualTo(new Text(revision));
        var properties = entities.Values.Where(entity => entity.Name == "PROPERTY_DEFINITION" &&
            entity.Parameters[2] is Reference reference && reference.Id == definitionId).ToArray();
        await Assert.That(properties.Length).IsEqualTo(partNumber.Length == 0 ? 0 : 1);
        if (partNumber.Length == 0)
            return;

        var property = properties.Single();
        await Assert.That(property.Parameters[0]).IsEqualTo(new Text("part_number"));
        await Assert.That(property.Parameters[1]).IsEqualTo(new Text(""));
        var link = entities.Values.Single(entity => entity.Name == "PROPERTY_DEFINITION_REPRESENTATION" &&
            entity.Parameters[0] is Reference reference && reference.Id == property.Id);
        var value = entities[((Reference)link.Parameters[1]).Id];
        await Assert.That(value.Name).IsEqualTo("REPRESENTATION");
        await Assert.That(value.Parameters[0]).IsEqualTo(new Text(""));
        var item = entities[((Reference)((List)value.Parameters[1]).Items.Single()).Id];
        await Assert.That(item.Name).IsEqualTo("DESCRIPTIVE_REPRESENTATION_ITEM");
        await Assert.That(item.Parameters[0]).IsEqualTo(new Text(""));
        await Assert.That(item.Parameters[1]).IsEqualTo(new Text(partNumber));
        await Assert.That(value.Parameters[2]).IsEqualTo(entities[definition.Shapes.Single()].Parameters[2]);
        await Assert.That(property.Id < item.Id && item.Id < value.Id && value.Id < link.Id &&
            link.Id < definition.Shapes.Single()).IsTrue();
    }
}
