using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAssemblyRecordPlacementTests
{
    // Source-derived from product/tests.rs::refusals_say_why, including both original definitions.
    private const string ProductData = """
        #8=PRODUCT_DEFINITION_CONTEXT('part definition',#9,'design');
        #9=APPLICATION_CONTEXT('');
        #100=CLOSED_SHELL('',());
        #101=MANIFOLD_SOLID_BREP('Cube',#100);
        #51=PRODUCT('A','A','',(#52));
        #52=PRODUCT_CONTEXT('',#9,'mechanical');
        #53=PRODUCT_DEFINITION_FORMATION('','',#51);
        #50=PRODUCT_DEFINITION('design','',#53,#8);
        #54=PRODUCT_DEFINITION_SHAPE('','',#50);
        #71=PRODUCT('B','B','',(#72));
        #72=PRODUCT_CONTEXT('',#9,'mechanical');
        #73=PRODUCT_DEFINITION_FORMATION('','',#71);
        #70=PRODUCT_DEFINITION('design','',#73,#8);
        #74=PRODUCT_DEFINITION_SHAPE('','',#70);
        """;

    // The authored 1e308 mm unit keeps x=1 finite and makes x=2 overflow only in its own context.
    private const string MixedUnits = """
        #20=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#21))REPRESENTATION_CONTEXT('',''));
        #21=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
        #30=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#31,#999))REPRESENTATION_CONTEXT('',''));
        #31=(CONVERSION_BASED_UNIT('large millimetres',#32)LENGTH_UNIT()NAMED_UNIT(*));
        #32=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E308),#21);
        """;

    /// <summary>Refuses the pinned zero-scale mapped operator during the product Record read.</summary>
    [Test]
    public async Task Should_refuse_zero_scale_while_reading_the_record()
    {
        await Assert.That(() => Read(Mapped("CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#113,0.,$)")))
            .Throws<StepGeometryDataException>().WithMessageMatching("STEP instance #110.*mapping target #114*operator scale*");
    }

    /// <summary>Keeps source identities and authored placements with finite signed or unset scale.</summary>
    [Test]
    [Arguments("1.")]
    [Arguments("-2.")]
    [Arguments("$")]
    [Arguments("*")]
    public async Task Should_keep_mapped_entity_ids_when_an_operator_scale_is_admissible(string scale)
    {
        var structure = Read(Mapped($"CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#113,{scale},$)"));

        await Assert.That(structure.Roots.SequenceEqual([50UL, 70UL])).IsTrue();
        await Assert.That(structure.Definitions[50].Shapes.Single()).IsEqualTo(60UL);
        await Assert.That(structure.Representations[60].Items.Single()).IsEqualTo(110UL);
        await Assert.That(structure.Exchange.Entities[110].Parameters[2]).IsEqualTo((StepParameter)new StepParameter.Reference(114));
        await Assert.That(structure.Maps[111]).IsEqualTo(new StepRepresentationMap(120, 112));
        await Assert.That(structure.Representations[120].Items.Single()).IsEqualTo(101UL);
    }

    /// <summary>Checks the named nonuniform scale slots and bounds during initial Record reads.</summary>
    [Test]
    [Arguments("0.,$,$,3.", "operator scale")]
    [Arguments("2.,$,0.,3.", "operator scale2")]
    [Arguments("2.,$,$,-0.", "operator scale3")]
    [Arguments("2.,$,1.E9,3.", "operator scale2")]
    [Arguments("2.,$,$,1.E400", "operator scale3")]
    public async Task Should_refuse_invalid_nonuniform_scale_in_its_authored_slot(string attributes, string slot)
    {
        var file = Mapped($"CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM('',$,$,#113,{attributes})");

        await Assert.That(() => Read(file)).Throws<StepGeometryDataException>()
            .WithMessageMatching($"STEP instance #110.*mapping target #114*{slot} must*");
    }

    /// <summary>Preserves tiny and parallel authored directions at the raw Record layer.</summary>
    [Test]
    public async Task Should_keep_raw_nonuniform_axes_and_leave_unrelated_operators_unread()
    {
        var file = Mapped("CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM('item','operator','description',#115,#115,#113,-2.,$,$,-3.)",
            "#115=DIRECTION('',(1.E-30,0.,0.)); #116=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#113,0.,$);");
        var structure = Read(file);

        await Assert.That(structure.Representations[60].Items.Single()).IsEqualTo(110UL);
        await Assert.That(new StepGeometryRecordReader(structure.Exchange).ReadDirection(115))
            .IsEqualTo(new Coordinate3(1e-30, 0, 0));
    }

    /// <summary>Reports a zero operator direction without applying kernel orthogonality rules.</summary>
    [Test]
    public async Task Should_refuse_an_all_zero_raw_operator_direction()
    {
        var file = Mapped("CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#115,$,#113,1.,$)", "#115=DIRECTION('',(0.,0.,0.));");

        await Assert.That(() => Read(file)).Throws<StepGeometryDataException>()
            .WithMessageMatching("STEP instance #110.*mapping target #114*STEP instance #115.*direction ratios are all zero*");
    }

    /// <summary>Checks the same map frame separately in the containing and mapped length units.</summary>
    [Test]
    [Arguments(true, 110, "mapping target")]
    [Arguments(false, 111, "mapping origin")]
    public async Task Should_validate_each_use_of_a_map_frame_in_its_own_context(bool targetUsesWideUnit, int owner, string role)
    {
        var valid = Read(MixedMap(targetUsesWideUnit, "1."));
        await Assert.That(valid.Maps[111]).IsEqualTo(new StepRepresentationMap(120, 114));
        await Assert.That(valid.Representations[60].ContextId).IsEqualTo((ulong?)(targetUsesWideUnit ? 30 : 20));
        await Assert.That(valid.Representations[120].ContextId).IsEqualTo((ulong?)(targetUsesWideUnit ? 20 : 30));

        await Assert.That(() => Read(MixedMap(targetUsesWideUnit, "2."))).Throws<StepGeometryDataException>()
            .WithMessageMatching($"STEP instance #{owner}.*{role} #114*scaled coordinates are not finite*");
    }

    /// <summary>Checks the authored relationship items in their matching representation units after ordering them.</summary>
    [Test]
    public async Task Should_match_swapped_relationship_items_to_their_contexts()
    {
        var valid = Read(MixedRelationship("1."));
        await Assert.That(valid.Relationships[130].Placement).IsEqualTo((StepRelationshipPlacement?)new StepRelationshipPlacement.Frames(125, 126));

        await Assert.That(() => Read(MixedRelationship("2."))).Throws<StepGeometryDataException>()
            .WithMessageMatching("STEP instance #130.*second transform item #126*scaled coordinates are not finite*");
    }

    /// <summary>Checks a single relationship operator in its second representation's units.</summary>
    [Test]
    public async Task Should_use_the_second_context_for_a_relationship_operator()
    {
        var valid = Read(MixedRelationship("1.", singleOperator: true));
        await Assert.That(valid.Relationships[130].Placement).IsEqualTo((StepRelationshipPlacement?)new StepRelationshipPlacement.Operator(131));

        await Assert.That(() => Read(MixedRelationship("2.", singleOperator: true))).Throws<StepGeometryDataException>()
            .WithMessageMatching("STEP instance #130.*relationship transformation #131*scaled coordinates are not finite*");
    }

    private static string Mapped(string definition, string extra = "") => $$"""
        #60=SHAPE_REPRESENTATION('',(#110),$);
        #61=SHAPE_DEFINITION_REPRESENTATION(#54,#60);
        #110=MAPPED_ITEM('',#111,#114);
        #112=AXIS2_PLACEMENT_3D('',#113,$,$);
        #113=CARTESIAN_POINT('',(0.,0.,0.));
        #114={{definition}};
        #111=REPRESENTATION_MAP(#112,#120);
        #120=SHAPE_REPRESENTATION('',(#101),$);
        {{extra}}
        """;

    private static string MixedMap(bool targetUsesWideUnit, string coordinate) => $$"""
        {{MixedUnits}}
        #60=SHAPE_REPRESENTATION('',(#110),#{{(targetUsesWideUnit ? 30 : 20)}});
        #61=SHAPE_DEFINITION_REPRESENTATION(#54,#60);
        #110=MAPPED_ITEM('',#111,#114);
        #111=REPRESENTATION_MAP(#114,#120);
        #113=CARTESIAN_POINT('',({{coordinate}},0.,0.));
        #114=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#113,1.,$);
        #120=SHAPE_REPRESENTATION('',(#101),#{{(targetUsesWideUnit ? 20 : 30)}});
        """;

    private static string MixedRelationship(string secondCoordinate, bool singleOperator = false) => $$"""
        {{MixedUnits}}
        #60=SHAPE_REPRESENTATION('',(#125),#20);
        #61=SHAPE_DEFINITION_REPRESENTATION(#54,#60);
        #120=SHAPE_REPRESENTATION('',(#101,#126),#30);
        #125=AXIS2_PLACEMENT_3D('',#127,$,$);
        #126=AXIS2_PLACEMENT_3D('',#128,$,$);
        #127=CARTESIAN_POINT('',(2.,0.,0.));
        #128=CARTESIAN_POINT('',({{secondCoordinate}},0.,0.));
        #130=REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION('','',#60,#120,#131);
        #131={{(singleOperator ? "CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#128,1.,$)" : "ITEM_DEFINED_TRANSFORMATION('','',#126,#125)")}};
        """;

    private static StepProductStructure Read(string data) => StepProductStructure.Read(StepPart21.Parse($$"""
        ISO-10303-21;
        HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
        DATA;
        {{ProductData}}
        {{data}}
        ENDSEC;
        END-ISO-10303-21;
        """));
}
