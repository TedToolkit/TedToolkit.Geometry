// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_part_placed_scaled_is_measured_in_its_own_coordinates in the pinned kernel's step_in/tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepScaledValidationTests
{
    private const double LocalVolume = 3000 * Math.PI;
    private const double WorldVolume = 8 * LocalVolume;
    private const string Placement = "#88=ITEM_DEFINED_TRANSFORMATION('','',#25,#83);";
    private const string ScaledPlacement = "#88=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#82,$,#80,2.,#81);";

    /// <summary>Refuses coincident or nearly parallel first and third axes when deriving the omitted second axis.</summary>
    [Test]
    [Arguments("1.E7,2.E7,3.E7", "1.E7,2.E7,3.E7")]
    [Arguments("1.,1.E-13,0.", "1.,0.,0.")]
    [Arguments("1.E-6,0.,1.E8", "$")]
    public async Task Should_refuse_parallel_axes_when_the_second_is_omitted(string x, string z)
    {
        var reader = ReadOperator(x, z);
        await Assert.That(() => reader.ReadAssemblyPlacement(88)).Throws<StepGeometryException>();
    }

    /// <summary>Preserves the sign of projected global Y and uses the cross product when the projection vanishes.</summary>
    [Test]
    [Arguments("0.,1.,0.", 0, 1, -1, 0)]
    [Arguments("-1.,0.,0.", -1, 0, 0, 1)]
    public async Task Should_derive_the_native_second_axis(string x, int xx, int xy, int yx, int yy)
    {
        var axes = ReadOperator(x, "0.,0.,1.").ReadAssemblyPlacement(88);
        await Assert.That(axes.XAxis).IsEqualTo(new Vector3d(2 * xx, 2 * xy, 0));
        await Assert.That(axes.YAxis).IsEqualTo(new Vector3d(2 * yx, 2 * yy, 0));
        await Assert.That(axes.ZAxis).IsEqualTo(new Vector3d(0, 0, 2));
    }

    /// <summary>Derives the native frame when the second axis and either the first or third axis are omitted.</summary>
    [Test]
    [Arguments("0.,1.,0.", "$", "+Y", "-X", "+Z")]
    [Arguments("2.E-4,0.,1.E8", "$", "+X", "+Y", "+Z")]
    [Arguments("1.E-14,0.,1.E-6", "$", "+X", "+Y", "+Z")]
    [Arguments("$", "1.,0.,0.", "+Y", "+Z", "+X")]
    [Arguments("$", "-3.,0.,0.", "+Y", "-Z", "-X")]
    [Arguments("$", "0.,0.,-2.", "+X", "+Y", "-Z")]
    public async Task Should_derive_the_default_operator_axes(string x, string z, string expectedX, string expectedY, string expectedZ)
    {
        var axes = ReadOperator(x, z).ReadAssemblyPlacement(88);
        await Assert.That(axes.XAxis).IsEqualTo(ScaledAxis(expectedX));
        await Assert.That(axes.YAxis).IsEqualTo(ScaledAxis(expectedY));
        await Assert.That(axes.ZAxis).IsEqualTo(ScaledAxis(expectedZ));

        static Vector3d ScaledAxis(string axis) => axis switch
        {
            "+X" => new(2, 0, 0),
            "-X" => new(-2, 0, 0),
            "+Y" => new(0, 2, 0),
            "+Z" => new(0, 0, 2),
            "-Z" => new(0, 0, -2),
            _ => throw new ArgumentOutOfRangeException(nameof(axis)),
        };
    }

    /// <summary>Retains the Cartesian basis and signed scale when all three axes are omitted.</summary>
    [Test]
    public async Task Should_keep_the_signed_cartesian_scale_when_all_axes_are_omitted()
    {
        var axes = ReadOperator(null, null, scale: "-2.").ReadAssemblyPlacement(88);
        await Assert.That(axes.XAxis).IsEqualTo(new Vector3d(-2, 0, 0));
        await Assert.That(axes.YAxis).IsEqualTo(new Vector3d(0, -2, 0));
        await Assert.That(axes.ZAxis).IsEqualTo(new Vector3d(0, 0, -2));
    }

    /// <summary>Preserves an explicitly authored second direction when the other axes are omitted.</summary>
    [Test]
    public async Task Should_keep_an_explicit_second_axis_with_the_original_cartesian_defaults()
    {
        var axes = ReadOperator(null, null, y: "1.,1.,0.").ReadAssemblyPlacement(88);
        var scale = Math.Sqrt(2);
        await Assert.That(axes.XAxis).IsEqualTo(new Vector3d(2, 0, 0));
        await Assert.That(axes.YAxis.Subtract(new(scale, scale, 0)).Length).IsLessThan(1e-14);
        await Assert.That(axes.ZAxis).IsEqualTo(new Vector3d(0, 0, 2));
    }

    /// <summary>Places a scaled cylinder in world coordinates and validates stated geometry in the original part coordinates.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_validate_the_scaled_occurrence_in_the_parts_own_coordinates(bool stateWorldVolume)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "cylinder_placed.step");
        var source = File.ReadAllText(path);
        await Assert.That(source.Contains(Placement, StringComparison.Ordinal)).IsTrue();
        var scaled = source.Replace(Placement, ScaledPlacement, StringComparison.Ordinal);
        var statedVolume = stateWorldVolume ? WorldVolume : LocalVolume;
        var figures = $$"""
            #300=PROPERTY_DEFINITION('geometric validation property','volume and centre',#21);
            #301=REPRESENTATION('',(#302,#303),#5);
            #302=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE({{StepPart21Writer.FormatReal(statedVolume)}}),#304);
            #303=CARTESIAN_POINT('centre point',(0.,0.,15.));
            #304=DERIVED_UNIT((#305));
            #305=DERIVED_UNIT_ELEMENT(#1,3.);
            #306=PROPERTY_DEFINITION_REPRESENTATION(#300,#301);
            """;
        var exchange = StepPart21.Parse(scaled.Insert(scaled.LastIndexOf("ENDSEC;", StringComparison.Ordinal), figures + "\n"));
        var structure = StepProductStructure.Read(exchange);
        await Assert.That(structure.Roots.SequenceEqual(new[] { 12UL })).IsTrue();
        var placements = StepAssemblyOperations.GetPlacedBodies(structure);
        await Assert.That(placements.Length).IsEqualTo(1);
        var occurrence = placements[0];
        await Assert.That(occurrence.EntityId).IsEqualTo(73UL);
        await Assert.That(occurrence.RepresentationContextId).IsEqualTo((ulong?)5);

        var placement = occurrence.Placement;
        var origin = new Point3d(40, -25, 10);
        var x = 2 / Math.Sqrt(2);
        var y = 2 / Math.Sqrt(6);
        var z = 2 / Math.Sqrt(3);
        await Assert.That(placement.Origin).IsEqualTo(origin);
        await Assert.That(placement.XAxis.Subtract(new(x, -x, 0)).Length).IsLessThan(1e-12);
        await Assert.That(placement.YAxis.Subtract(new(y, y, -2 * y)).Length).IsLessThan(1e-12);
        await Assert.That(placement.ZAxis.Subtract(new(z, z, z)).Length).IsLessThan(1e-12);
        await Assert.That(placement.XAxis.Dot(placement.YAxis.Cross(placement.ZAxis))).IsEqualTo(8).Within(1e-12);

        var import = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(import.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", import.Failures.Select(failure => failure.Message)));
        await Assert.That(import.Bodies.Length).IsEqualTo(1);
        var imported = import.Bodies[0];
        await Assert.That(imported.SourceEntityId).IsEqualTo(occurrence.EntityId);
        await Assert.That(imported.RepresentationContextId).IsEqualTo(occurrence.RepresentationContextId);
        var part = BrepConverter.ToKernel(imported.Record, validateTopology: true);
        var world = part.Transform(placement);
        await Assert.That(part.IsManifoldSolid && world.IsManifoldSolid).IsTrue();
        await Assert.That(part.TryGetMassProperties(1, default, out var localMass)).IsTrue();
        await Assert.That(world.TryGetMassProperties(1, default, out var worldMass)).IsTrue();
        await Assert.That(Math.Abs(localMass.Volume / LocalVolume - 1)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(worldMass.Volume / WorldVolume - 1)).IsLessThan(1e-6);
        await Assert.That(localMass.Centroid.OffsetFrom(new(0, 0, 15)).Length).IsLessThan(1e-6);
        var worldCentre = origin.Along(new(z, z, z), 15);
        await Assert.That(worldMass.Centroid.OffsetFrom(worldCentre).Length).IsLessThan(1e-6);

        var authored = StepGeometricValidation.ReadStated(exchange);
        await Assert.That(authored.Length).IsEqualTo(2);
        await Assert.That(authored.All(property => property.PropertyId == 300 && property.ProductDefinitionId == 20)).IsTrue();
        await Assert.That(authored.Select(property => property.Quantity).OfType<StepGeometricQuantity.Volume>().Single().Value)
            .IsEqualTo(statedVolume);
        var centre = authored.Select(property => property.Quantity).OfType<StepGeometricQuantity.Centre>().Single().Value;
        await Assert.That(centre.X == 0 && centre.Y == 0 && centre.Z == 15).IsTrue();

        var diagnostics = StepGeometryReader.CheckGeometricValidation(structure, import);
        if (!stateWorldVolume)
        {
            await Assert.That(diagnostics.IsEmpty).IsTrue();
            return;
        }

        await Assert.That(diagnostics.Length).IsEqualTo(1);
        var issue = diagnostics[0];
        await Assert.That(issue.Status).IsEqualTo(StepGeometricValidationStatus.Difference);
        await Assert.That(issue.Property.PropertyId).IsEqualTo(300UL);
        await Assert.That(issue.Property.ProductDefinitionId).IsEqualTo(20UL);
        var value = ((StepGeometricQuantity.Volume)issue.Measured!).Value;
        var stated = ((StepGeometricQuantity.Volume)issue.Property.Quantity).Value;
        await Assert.That(Math.Abs(value / LocalVolume - 1)).IsLessThan(1e-6);
        await Assert.That(100 * (stated - value) / stated).IsEqualTo(87.5).Within(1e-4);
    }

    private static StepGeometryReader ReadOperator(string? x, string? z, string? y = null, string scale = "2.")
    {
        var (first, firstReference) = Direction(82, x);
        var (second, secondReference) = Direction(83, y);
        var (third, thirdReference) = Direction(81, z);
        return new(StepPart21.Parse($$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;
            #80=CARTESIAN_POINT('',(40.,-25.,10.));
            {{first}}{{second}}{{third}}
            #88=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',{{firstReference}},{{secondReference}},#80,{{scale}},{{thirdReference}});
            ENDSEC;END-ISO-10303-21;
            """));

        static (string Definition, string Reference) Direction(int id, string? ratios) =>
            ratios is null or "$" ? (string.Empty, "$") : ($"#{id}=DIRECTION('',({ratios}));", $"#{id}");
    }
}
