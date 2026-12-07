// SPDX-License-Identifier: Apache-2.0
// Extends the quarter elbow in tests/Reference/Step/step_bands.stp: face #321, rim bounds #319 and #320.
// SolidCore's seam join in assembly/seams.rs::join_by_seam retains an unrelated loop on the face.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTorusTubeBandHoleTests
{
    private const double MajorRadius = 20;
    private const double MinorRadius = 5;
    private static readonly Text Name = new("");
    private static readonly Enumeration True = new("T");
    private static readonly Enumeration False = new("F");

    /// <summary>Retains four unrelated trims and the original two-use circular seam on one torus tube face.</summary>
    [Test]
    public async Task Should_preserve_an_isolated_hole_when_joining_the_torus_tube_rims()
    {
        var (reader, id) = ReadBand(Math.PI / 3, 2 * Math.PI / 3);
        var record = reader.ReadShell(id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        await Assert.That(record.Edges.Length).IsEqualTo(7);
        await Assert.That(record.Vertices.Length).IsEqualTo(6);
        var exterior = record.Loops[face.Loops[0]].Trims;
        var hole = record.Loops[face.Loops[1]].Trims;
        var seamUses = exterior.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seamUses.Count(trim => trim.IsReversed)).IsEqualTo(1);
        await Assert.That(hole.Length).IsEqualTo(4);
        await Assert.That(hole.Select(trim => trim.Edge).Distinct().Count()).IsEqualTo(4);
        await Assert.That(hole.Any(trim => exterior.Any(outside => outside.Edge == trim.Edge))).IsFalse();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var edge = body.GetEdge(new(seamUses.Key!.Value));
        var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(middle.OffsetFrom(new(MajorRadius / Math.Sqrt(2) + MinorRadius / Math.Sqrt(2),
            MajorRadius / Math.Sqrt(2) + MinorRadius / Math.Sqrt(2), 0)).Length).IsLessThan(1e-8);
        await Assert.That(body.CheckFaceLoops(new(0), checkIntersections: true).Length).IsEqualTo(0);

        var surfaceArea = MajorRadius * MinorRadius * Math.PI * Math.PI;
        // The integral of cos(v) vanishes over [pi/3, 2pi/3]. The hole spans pi/6 in longitude.
        var holeArea = MajorRadius * MinorRadius * Math.PI / 6 * (Math.PI / 3);
        var measured = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(surfaceArea - holeArea).Within(1e-5);
    }

    /// <summary>Declines a window that crosses the seam fixed by both authored rim starts.</summary>
    [Test]
    public async Task Should_refuse_a_hole_crossing_the_chosen_tube_seam()
    {
        var (reader, id) = ReadBand(-Math.PI / 6, Math.PI / 6);
        await Assert.That(() => reader.ReadShell(id)).Throws<StepGeometryException>()
            .WithMessageMatching("*torus tube band hole*selected seam chart*");
    }

    /// <summary>Refuses a self-crossing hole whose net winding appears clockwise by a signed area test.</summary>
    [Test]
    public async Task Should_refuse_a_clockwise_net_bowtie_inside_the_tube_seam()
    {
        var (reader, id) = ReadBand(Math.PI / 3, 2 * Math.PI / 3, crossedEdges: true);
        await Assert.That(() => reader.ReadShell(id)).Throws<StepGeometryException>()
            .WithMessageMatching("*torus tube band hole*selected seam chart*");
    }

    private static (StepGeometryReader Reader, ulong Shell) ReadBand(double startTube, double endTube, bool crossedEdges = false)
    {
        var data = new StepPart21Writer();
        var geometry = new StepGeometryWriter(data);
        var torus = new TorusSurface3d(Frame3d.Identity, MajorRadius, MinorRadius);
        var support = geometry.AddSurface(torus);
        var first = AddRim(Frame3d.Identity.XAxis, isOuter: true);
        var second = AddRim(Frame3d.Identity.YAxis, isOuter: false);

        // Author the window on exact torus iso curves with their original spline parameters.
        // This construction chart covers both window variants without splitting at the selected STEP seam.
        var label = new TorusFaceLabel(Frame3d.Identity, MajorRadius, MinorRadius, 0);
        var form = SurfaceSplineForm.Create(label, new(0, -Math.PI / 2, Math.PI / 2, 3 * Math.PI / 2));
        var low = form.ToSplineParameters(new(Math.PI / 6, startTube));
        var high = form.ToSplineParameters(new(Math.PI / 3, endTube));
        Point2d[] outline = crossedEdges
            ? [low, new(high.X - (high.X - low.X) / 4, high.Y), new(low.X, high.Y), new(high.X, low.Y)]
            : [low, new(low.X, high.Y), high, new(high.X, low.Y)];
        var corners = Array.ConvertAll(outline, AddVertex);
        ParameterInterval u = new(low.X, high.X);
        ParameterInterval v = new(low.Y, high.Y);
        var hole = AddBound(crossedEdges
            ? [AddComposedSide(0, 1), AddComposedSide(1, 2), AddComposedSide(2, 3), AddComposedSide(3, 0)]
            :
            [
                AddUse(form.CreateIsoTrimAtU(low.X, v).Curve, corners[0], corners[1], forward: true),
                AddUse(form.CreateIsoTrimAtV(high.Y, u).Curve, corners[1], corners[2], forward: true),
                AddUse(form.CreateIsoTrimAtU(high.X, v).Curve, corners[3], corners[2], forward: false),
                AddUse(form.CreateIsoTrimAtV(low.Y, u).Curve, corners[0], corners[3], forward: false),
            ], isOuter: false);
        var face = data.AddDistinct("ADVANCED_FACE", Name,
            new List([new Reference(first), new Reference(second), new Reference(hole)]), new Reference(support), True);
        var shell = data.AddDistinct("OPEN_SHELL", Name, new List([new Reference(face)]));
        return (new StepGeometryReader(StepPart21.Parse(data.WriteFile("torus-tube-band-hole.stp", "AUTOMOTIVE_DESIGN"))), shell);

        ulong AddVertex(Point2d point) => data.AddDistinct("VERTEX_POINT", Name,
            new Reference(geometry.AddPoint(form.Spline.Evaluate(point.X, point.Y))));

        ulong AddComposedSide(int start, int end)
        {
            // An affine UV diagonal lifts to an exact rational spline. The two diagonal sides
            // cross while the shortened top diagonal leaves a net clockwise area.
            var a = outline[start];
            var b = outline[end];
            var guide = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [0, 0, 1, 1]);
            var (space, _) = form.Spline.ComposeHomogeneousTrim(guide);
            return AddUse(space, corners[start], corners[end], forward: true);
        }

        ulong AddRim(Vector3d radial, bool isOuter)
        {
            var center = new Point3d(radial.X * MajorRadius, radial.Y * MajorRadius, 0);
            if (!Frame3d.TryCreate(center, radial, new(0, 0, 1), out var frame))
                throw new InvalidOperationException("The fixture needs a regular tube rim placement.");
            var circle = new Circle3d(frame, MinorRadius);
            var vertex = data.AddDistinct("VERTEX_POINT", Name, new Reference(geometry.AddPoint(circle.Evaluate(0))));
            return AddBound([AddUse(circle, vertex, vertex, forward: !isOuter)], isOuter);
        }

        ulong AddUse(ICurve3d curve, ulong start, ulong end, bool forward)
        {
            var authored = data.AddDistinct("EDGE_CURVE", Name, new Reference(start), new Reference(end),
                new Reference(geometry.AddCurve(curve)), True);
            return data.AddDistinct("ORIENTED_EDGE", Name, new Derived(), new Derived(), new Reference(authored), forward ? True : False);
        }

        ulong AddBound(ulong[] uses, bool isOuter)
        {
            var loop = data.AddDistinct("EDGE_LOOP", Name, new List([.. uses.Select(id => (StepParameter)new Reference(id))]));
            return data.AddDistinct(isOuter ? "FACE_OUTER_BOUND" : "FACE_BOUND", Name, new Reference(loop), True);
        }
    }
}
