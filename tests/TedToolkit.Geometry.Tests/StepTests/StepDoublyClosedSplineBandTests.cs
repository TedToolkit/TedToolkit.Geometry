// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology_tests.rs::a_band_on_a_spline_closed_in_both_parameters_keeps_its_face.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepDoublyClosedSplineBandTests
{
    private static readonly Text Name = new("");
    private static readonly Enumeration True = new("T");
    private static readonly Enumeration False = new("F");

    /// <summary>Closes the rational torus band on the upper half of the support and retains both annulus rims.</summary>
    [Test]
    public async Task Should_choose_the_upper_seam_for_the_two_rims_of_a_doubly_closed_spline()
    {
        var (exchange, supportId, solidId) = BuildPart(crossAxes: false);
        var authored = new StepGeometryRecordReader(exchange).ReadSplineSurface(supportId);
        await Assert.That((authored.CountU, authored.CountV)).IsEqualTo((9, 9));
        await Assert.That((authored.ClosedU, authored.ClosedV)).IsEqualTo((StepLogical.True, StepLogical.True));

        var record = new StepGeometryReader(exchange).ReadSolid(solidId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((2, 3, 2));
        var wallIndex = record.Faces[0].Surface is not null && record.Faces[0].Plane is null ? 0 : 1;
        var wall = record.Faces[wallIndex];
        var annulus = record.Faces[1 - wallIndex];
        await Assert.That(wall.Surface!.Weights.IsEmpty).IsFalse();
        await Assert.That(annulus.Plane is not null).IsTrue();
        var wallTrims = record.Loops[wall.Loops.Single()].Trims;
        var seamUses = wallTrims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seamUses.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var rimIds = annulus.Loops.SelectMany(loop => record.Loops[loop].Trims).Select(trim => trim.Edge);
        await Assert.That(rimIds).IsEquivalentTo(wallTrims.Where(trim => trim.Edge != seamUses.Key).Select(trim => trim.Edge));

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var seam = body.GetEdge(new(seamUses.Key!.Value));
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Midpoint).OffsetFrom(new(20, 0, 5)).Length).IsLessThan(1e-8);
        var wallSurface = body.GetFace(new(wallIndex)).Surface;
        foreach (var trim in wallTrims)
        {
            var guide = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            var edge = body.GetEdge(new(trim.Edge!.Value));
            await Assert.That((guide.DomainStart, guide.DomainEnd)).IsEqualTo((edge.Interval.Min, edge.Interval.Max));
            for (var station = 0; station <= 16; station++)
            {
                var t = edge.Interval.Evaluate(station / 16d);
                var uv = guide.Evaluate(t);
                await Assert.That(wallSurface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThan(1e-8);
            }
        }

        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-7)).IsEqualTo(200 * Math.PI * Math.PI + 400 * Math.PI).Within(1e-3);
        await Assert.That(body.GetVolume(relativeTolerance: 1e-7)).IsEqualTo(500 * Math.PI * Math.PI).Within(1e-3);
    }

    /// <summary>Rejects two individually valid winding rims that wind in different chart parameters.</summary>
    [Test]
    public async Task Should_refuse_rims_winding_in_different_directions_on_the_same_support()
    {
        var (exchange, _, shellId) = BuildPart(crossAxes: true);
        await Assert.That(() => new StepGeometryReader(exchange).ReadShell(shellId)).Throws<StepGeometryException>()
            .WithMessageMatching("*bounds wind in different spline parameters*");
    }

    private static (StepExchange Exchange, ulong Support, ulong Body) BuildPart(bool crossAxes)
    {
        var data = new StepPart21Writer();
        var geometry = new StepGeometryWriter(data);
        var form = SurfaceSplineForm.Create(new TorusFaceLabel(Frame3d.Identity, 20, 5, 0), new(0, 0, Math.Tau, Math.Tau));
        var support = geometry.AddSurface(form.Spline);
        var outer = AddRim(new(Frame3d.Identity, 25));
        if (!Frame3d.TryCreate(new(-20, 0, 0), new(-1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The fixture needs an orthonormal torus meridian.");
        var inner = crossAxes ? AddRim(new(meridian, 5)) : AddRim(new(Frame3d.Identity, 15));
        var wall = AddFace(support, outer, inner, forwardOuter: true, forwardFace: true);
        if (crossAxes)
        {
            var sheet = data.AddDistinct("OPEN_SHELL", Name, new List([new Reference(wall)]));
            return (ReadFile(), support, sheet);
        }
        var plane = geometry.AddSurface(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)));
        var annulus = AddFace(plane, outer, inner, forwardOuter: false, forwardFace: false);
        var shell = data.AddDistinct("CLOSED_SHELL", Name, new List([new Reference(wall), new Reference(annulus)]));
        var solid = data.AddDistinct("MANIFOLD_SOLID_BREP", Name, new Reference(shell));
        return (ReadFile(), support, solid);

        StepExchange ReadFile() => StepPart21.Parse(data.WriteFile("doubly-closed-spline-band.stp", "AUTOMOTIVE_DESIGN")
            .Replace(".UNSPECIFIED.,.U.,.U.,.U.)", ".UNSPECIFIED.,.T.,.T.,.U.)", StringComparison.Ordinal));

        ulong AddRim(Circle3d curve)
        {
            var vertex = data.AddDistinct("VERTEX_POINT", Name, new Reference(geometry.AddPoint(curve.Evaluate(0))));
            return data.AddDistinct("EDGE_CURVE", Name, new Reference(vertex), new Reference(vertex),
                new Reference(geometry.AddCurve(curve)), True);
        }

        ulong AddFace(ulong surface, ulong first, ulong second, bool forwardOuter, bool forwardFace)
        {
            var a = AddBound(first, forwardOuter, isOuter: true);
            var b = AddBound(second, !forwardOuter, isOuter: false);
            return data.AddDistinct("ADVANCED_FACE", Name, new List([new Reference(a), new Reference(b)]),
                new Reference(surface), forwardFace ? True : False);
        }

        ulong AddBound(ulong edge, bool forward, bool isOuter)
        {
            var use = data.AddDistinct("ORIENTED_EDGE", Name, new Derived(), new Derived(), new Reference(edge), forward ? True : False);
            var loop = data.AddDistinct("EDGE_LOOP", Name, new List([new Reference(use)]));
            return data.AddDistinct(isOuter ? "FACE_OUTER_BOUND" : "FACE_BOUND", Name, new Reference(loop), True);
        }
    }
}
