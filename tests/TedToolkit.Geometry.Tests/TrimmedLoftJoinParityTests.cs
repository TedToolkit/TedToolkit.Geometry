using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrimmedLoftJoinParityTests
{
    // Extends the opposed-wall proof to active rectangles inside a larger chart.
    // The near_identical_many_span_sheets pin distinguishes a tolerant Boolean
    // mate from exact whole-chart identity.
    [Test]
    [Arguments(40, false, true, false)]
    [Arguments(64, true, false, true)]
    [Arguments(512, true, true, false)]
    public async Task Should_join_opposed_trimmed_walls_in_the_public_boolean_without_copying_their_unused_profiles(
        int spans, bool profile, bool height, bool reverse)
    {
        var lower = Extend(Loft(spans, false, 0), profile, height);
        var upper = Extend(Loft(spans, true, 1e-9), profile, height);
        var (a, b) = reverse ? (upper, lower) : (lower, upper);
        const double zone = 1e-7;
        var paired = Brep.TryPairLoftWalls(a, b, zone, default, out var left, out var right);
        await Assert.That(paired).IsTrue();
        await Assert.That(a.GetFace(left).Surface.ControlPointCountU).IsEqualTo(spans + (profile ? 9 : 3));
        await Assert.That(b.GetFace(right).Surface.ControlPointCountU).IsEqualTo(spans + (profile ? 9 : 3));
        var joined = Brep.Boolean(a, b, BrepBooleanOperation.Union, zone);
        await Assert.That(joined.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(joined.IsManifoldSolid).IsTrue();
        await Assert.That(joined.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(joined.GetVolume(1e-8)).IsEqualTo(32d).Within(1e-6);
        await Assert.That(joined.Faces.ToArray().All(face => face.Plane is not null)).IsTrue();
    }

    [Test]
    public async Task Should_decline_an_unequal_cell_trim_mismatch_or_nonrepresentable_cut_without_loosening_the_zone()
    {
        var lower = Extend(Loft(64, false, 0), true, true);
        var high = Loft(64, true, 1e-9);
        await Assert.That(Pair(high)).IsTrue();
        await Assert.That(Pair(Extend(high, true, true))).IsTrue();
        await Assert.That(Pair(Extend(high, true, true, malformed: true))).IsFalse();
        await Assert.That(Pair(Extend(high, true, true, roundPole: true))).IsFalse();
        await Assert.That(Pair(Extend(Loft(64, true, 1e-9, crossing: true), true, true))).IsFalse();
        await Assert.That(Pair(Extend(Loft(64, true, 1e-6), true, true))).IsFalse();
        await Assert.That(() => Brep.TryPairLoftWalls(lower, high, 1e-7, new(true), out _, out _)).Throws<OperationCanceledException>();

        bool Pair(Brep other) => Brep.TryPairLoftWalls(lower, other, 1e-7, default, out _, out _);
    }

    // Extend the underlying support while preserving all four model edges.
    // The unused U shoulders deliberately disagree between solids. Only the
    // central, clamped subchart belongs to the original capped loft.
    private static Brep Extend(Brep original, bool profile, bool height, bool malformed = false, bool roundPole = false)
    {
        var faces = original.Faces.ToArray();
        var loops = original.Loops.ToArray();
        var id = Array.FindIndex(faces, item => item.Plane is null);
        var face = faces[id];
        var wall = face.Surface;
        var pad = profile ? wall.DegreeU : 0;
        var count = wall.ControlPointCountU;
        var controls = new Point3d[(count + 2 * pad) * 2];
        for (var row = -pad; row < count + pad; row++)
        {
            var from = Math.Clamp(row, 0, count - 1);
            for (var column = 0; column < 2; column++)
            {
                var at = wall.ControlPoints[2 * from + column];
                var z = height ? column == 0 ? -1d : 3d : at.Z;
                if (roundPole && row == 17 && column == 0)
                    z = Math.BitIncrement(z);
                controls[2 * (row + pad) + column] = new(at.X, at.Y + (row - from), z);
            }
        }
        var knots = wall.KnotsU.ToArray();
        if (profile)
        {
            var middle = knots[1..^1].Select(u => .25 + .5 * u);
            knots = [0, 0, 0, 0, .. middle, 1, 1, 1, 1];
        }
        var extended = new BSplineSurface(wall.DegreeU, 1, controls, knots, [0, 0, 1, 1]);
        faces[id] = new(extended, face.Loops.ToArray(), face.FirstSideIsReversed);
        var loop = face.Loops[0].Index;
        var uses = loops[loop].Edges.ToArray();
        for (var i = 0; i < uses.Length; i++)
        {
            var line = (LineSegment3d)uses[i].ParameterCurve;
            var end = Map(line.End);
            if (malformed && i == 1)
                end = end with { Y = Math.BitIncrement(end.Y) };
            uses[i] = uses[i] with { ParameterCurve = new LineSegment3d(Map(line.Start), end) };
        }
        loops[loop] = new(uses);
        return new(original.Vertices.ToArray(), original.Edges.ToArray(), loops, faces, original.Shells.ToArray(),
            original.Regions.ToArray(), original.Tolerance);

        Point3d Map(Point3d p) => new(profile ? .25 + .5 * p.X : p.X, height ? .25 + .5 * p.Y : p.Y, 0);
    }

    private static Brep Loft(int spans, bool upper, double delta, bool crossing = false)
    {
        ImmutableArray<ICurve3d> Loop(double z)
        {
            var p = new Point3d[spans + 3];
            for (var i = 0; i < p.Length; i++)
            {
                var x = 4d * i / (spans + 2);
                var y = .04 * x * (4 - x) + delta * (1 + x) / 3;
                if (crossing && i == 21)
                    y -= 2e-8;
                p[i] = new(x, y, z);
            }
            double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, spans - 1).Select(i => i / (double)spans), 1, 1, 1, 1];
            var seam = new BSplineCurve(3, p, knots);
            var far = upper ? 2d : -2d;
            var first = new Point3d(0, far, z);
            var last = new Point3d(4, far, z);
            return upper
                ? [seam, new LineSegment3d(p[^1], last), new LineSegment3d(last, first), new LineSegment3d(first, p[0])]
                : [new LineSegment3d(first, last), new LineSegment3d(last, p[^1]), seam.Reverse(), new LineSegment3d(p[0], first)];
        }
        return BrepPrimitives.CreateLoft([Loop(0), Loop(2)], degree: 1);
    }
}
