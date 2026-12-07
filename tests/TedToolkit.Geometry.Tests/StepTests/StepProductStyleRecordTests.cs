// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/step/product/tests.rs.

using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepProductStyleRecordTests
{
    private const string Geometry = """
        #8=PRODUCT_DEFINITION_CONTEXT('part definition',#9,'design');
        #9=APPLICATION_CONTEXT('');
        #100=CLOSED_SHELL('',());
        #101=MANIFOLD_SOLID_BREP('Cube',#100);
        #102=ADVANCED_FACE('',(),#103,.T.);
        #103=PLANE('',$);
        """;

    // Pinned colours_of_bodies_and_faces, with the overrides written first to check instance-ID ordering.
    private const string StyledGeometry = """
        #90=OVER_RIDING_STYLED_ITEM('face',(#91),#102,#70);
        #91=PRESENTATION_STYLE_ASSIGNMENT((#92));
        #92=SURFACE_STYLE_USAGE(.BOTH.,#93);
        #93=SURFACE_SIDE_STYLE('',(#94,#97));
        #94=SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#95,(#96));
        #95=DRAUGHTING_PRE_DEFINED_COLOUR('red');
        #96=SURFACE_STYLE_TRANSPARENT(0.25);
        #97=SURFACE_STYLE_FILL_AREA(#98);
        #98=FILL_AREA_STYLE('',(#99));
        #99=FILL_AREA_STYLE_COLOUR('',#89);
        #89=DRAUGHTING_PRE_DEFINED_COLOUR('mauve');
        #70=STYLED_ITEM('body',(#71,#78),#101);
        #71=PRESENTATION_STYLE_ASSIGNMENT((#72));
        #72=SURFACE_STYLE_USAGE(.POSITIVE.,#73);
        #73=SURFACE_SIDE_STYLE('',(#74));
        #74=SURFACE_STYLE_FILL_AREA(#75);
        #75=FILL_AREA_STYLE('',(#76));
        #76=FILL_AREA_STYLE_COLOUR('',#77);
        #77=COLOUR_RGB('steel',0.2,0.25,1.5);
        #78=PRESENTATION_STYLE_ASSIGNMENT((#79));
        #79=CURVE_STYLE('',#80,POSITIVE_LENGTH_MEASURE(0.1),#81);
        #80=DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');
        #81=DRAUGHTING_PRE_DEFINED_COLOUR('black');
        """;

    private const string InvalidColor = """
        #170=STYLED_ITEM('',(#171),#101);
        #171=PRESENTATION_STYLE_ASSIGNMENT((#172));
        #172=SURFACE_STYLE_USAGE(.BOTH.,#173);
        #173=SURFACE_SIDE_STYLE('',(#174));
        #174=SURFACE_STYLE_RENDERING(.NORMAL_SHADING.,#175);
        """;

    /// <summary>Retains the native body and face styles with their original IDs and raw values.</summary>
    [Test]
    public async Task Should_read_body_and_face_metadata_in_instance_order()
    {
        var styles = Read(StyledGeometry).Styles;

        await Assert.That(styles.Select(style => style.EntityId).SequenceEqual([70UL, 90UL])).IsTrue();
        var body = styles[0];
        await Assert.That(body.Name).IsEqualTo("body");
        await Assert.That(body.ItemId).IsEqualTo(101UL);
        await Assert.That(body.OverridesId).IsNull();
        await Assert.That(body.SurfaceStyles.Single()).IsEqualTo(new StepSurfaceStyle(StepSurfaceStyleSide.Positive,
            new StepStyleColor.Rgb("steel", new(.2, .25, 1.5)), null, null));
        await Assert.That(body.CurveColors.Single()).IsEqualTo((StepStyleColor)new StepStyleColor.Predefined("black", new StepRgb(0, 0, 0)));

        var face = styles[1];
        await Assert.That(face.Name).IsEqualTo("face");
        await Assert.That(face.ItemId).IsEqualTo(102UL);
        await Assert.That(face.OverridesId).IsEqualTo((ulong?)70UL);
        await Assert.That(face.SurfaceStyles.Single()).IsEqualTo(new StepSurfaceStyle(StepSurfaceStyleSide.Both,
            new StepStyleColor.Predefined("mauve", null), new StepStyleColor.Predefined("red", new StepRgb(1, 0, 0)), .25));
        await Assert.That(face.CurveColors.IsEmpty).IsTrue();
    }

    /// <summary>Retains order inside a context assignment and keeps unknown names and side values observable.</summary>
    [Test]
    public async Task Should_read_direct_and_context_assigned_styles_without_resolving_overrides()
    {
        var styles = Read("""
            #70=STYLED_ITEM('body',(),#101);
            #90=CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM($,(#91,#92,#93),#102,#70,(#102));
            #91=PRESENTATION_STYLE_BY_CONTEXT((#81,$,#82,#83),#102);
            #81=SURFACE_STYLE_USAGE(.NEGATIVE.,#86);
            #82=CURVE_STYLE('',#102,$,#88);
            #83=PRESENTATION_STYLE_ASSIGNMENT((#999));
            #86=SURFACE_SIDE_STYLE('',(#84,#85));
            #84=SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#101,(#87,#999));
            #85=SURFACE_STYLE_RENDERING(.NORMAL_SHADING.,#89);
            #87=SURFACE_STYLE_TRANSPARENT(-0.25);
            #88=DRAUGHTING_PRE_DEFINED_COLOUR('Cyan');
            #89=DRAUGHTING_PRE_DEFINED_COLOUR('cyan');
            #92=SURFACE_STYLE_USAGE(.UNKNOWN.,#101);
            #93=CURVE_STYLE('',#102,$,#89);
            """).Styles;

        await Assert.That(styles[0].SurfaceStyles.IsEmpty).IsTrue();
        var face = styles[1];
        await Assert.That(face.EntityId).IsEqualTo(90UL);
        await Assert.That(face.Name).IsEqualTo("");
        await Assert.That(face.OverridesId).IsEqualTo((ulong?)70UL);
        await Assert.That(face.SurfaceStyles.Length).IsEqualTo(2);
        await Assert.That(face.SurfaceStyles[0]).IsEqualTo(new StepSurfaceStyle(StepSurfaceStyleSide.Negative,
            null, new StepStyleColor.Predefined("cyan", new StepRgb(0, 1, 1)), -.25));
        await Assert.That(face.SurfaceStyles[1]).IsEqualTo(new StepSurfaceStyle(StepSurfaceStyleSide.Both, null, null, null));
        await Assert.That(face.CurveColors.SequenceEqual([new StepStyleColor.Predefined("Cyan", null),
            new StepStyleColor.Predefined("cyan", new StepRgb(0, 1, 1))])).IsTrue();
    }

    /// <summary>Leaves the style list empty on the ordinary unstyled representation path.</summary>
    [Test]
    public async Task Should_keep_unstyled_representations_available()
    {
        var structure = Read("#60=SHAPE_REPRESENTATION('body',(#101),$);");

        await Assert.That(structure.Representations[60].Items.Single()).IsEqualTo(101UL);
        await Assert.That(structure.Styles.IsEmpty).IsTrue();
    }

    /// <summary>Reports a missing styled item or override reference with its original entity IDs.</summary>
    [Test]
    [Arguments("#170=STYLED_ITEM('',(),#999);", "styled item #170: missing entity #999")]
    [Arguments("#170=OVER_RIDING_STYLED_ITEM('',(),#101,#999);", "styled item #170: missing entity #999")]
    [Arguments("#170=STYLED_ITEM('',$,#101);", "styled item #170: styled item styles: expected a list")]
    public async Task Should_refuse_malformed_supported_style_references(string data, string reason)
    {
        var error = await Assert.That(() => Read(data)).Throws<FormatException>();

        await Assert.That(error!.Message).IsEqualTo(reason);
    }

    /// <summary>Refuses the pinned omitted component and values outside the decoded numeric range.</summary>
    [Test]
    [Arguments("$")]
    [Arguments("1.E9")]
    [Arguments("-1.E9")]
    [Arguments("1.E400")]
    public async Task Should_refuse_an_unreadable_green_component(string green)
    {
        var error = await Assert.That(() => Read(InvalidColor + $"\n#175=COLOUR_RGB('',1.,{green},0.);"))
            .Throws<FormatException>();

        await Assert.That(error!.Message).IsEqualTo("styled item #170: green: expected a number");
    }

    private static StepProductStructure Read(string data) => StepProductStructure.Read(StepPart21.Parse($$"""
        ISO-10303-21;
        HEADER;
        FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
        ENDSEC;
        DATA;
        {{Geometry}}
        {{data}}
        ENDSEC;
        END-ISO-10303-21;
        """));
}
