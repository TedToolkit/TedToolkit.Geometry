// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/cage_symmetry.rs::repeated and cage_symmetry/settling.rs,
// feature-forms/src/make_symmetric.rs::made and the Make Circular reporting limits.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The result of making a cage repeat around an axis.</summary>
public enum FormCircularProjectionStatus
{
    /// <summary>The projected cage and correspondence are available.</summary>
    Success,
    /// <summary>The axis, sector count, report tolerance or source cage is invalid.</summary>
    InvalidInput,
    /// <summary>The selected control does not exist.</summary>
    NoControl,
    /// <summary>The controls do not surround the axis.</summary>
    AxisMisses,
    /// <summary>The face layout or control positions do not repeat as requested.</summary>
    NotRepeated,
    /// <summary>The control on the axis or in a fixed group cannot name a sector.</summary>
    NoSector,
    /// <summary>One or more groups would meet on the axis despite neighbour repair.</summary>
    OnAxis,
    /// <summary>A face turns over, an edge crosses the axis or the axis pierces distinct face copies.</summary>
    Folded,
    /// <summary>The search spent its pairing allowance.</summary>
    TooMuchWork,
    /// <summary>The projected positions do not admit the same editable, distinguishable correspondence.</summary>
    AmbiguousControls,
}

/// <summary>Movement and mismatch statistics of a circular repeat, in model units.</summary>
/// <param name="Groups">Orbits with more than one control.</param>
/// <param name="Fixed">Controls carried onto themselves.</param>
/// <param name="Moved">Controls moved by more than the report tolerance.</param>
/// <param name="LargestMove">Maximum distance between an input and its result.</param>
/// <param name="Mismatched">Original controls missing their one-step partner by more than the tolerance.</param>
/// <param name="Deviation">Largest distance to an original partner after one step.</param>
public readonly record struct FormCircularReport(int Groups, int Fixed, int Moved, double LargestMove,
    int Mismatched, double Deviation);

/// <summary>Diagnostic evidence for a circular repeat refusal.</summary>
/// <param name="UnplacedGroups">Number of groups still on the axis for an OnAxis refusal.</param>
/// <param name="FittingSectors">Other fitting orders on NotRepeated, ascending. Null if the survey
/// was unnecessary or spent its allowance. An empty list means that no other order fits.</param>
public readonly record struct FormCircularRefusal(int UnplacedGroups = 0, ImmutableArray<int>? FittingSectors = null);

/// <summary>A repeated cage and its correspondence for further edits.</summary>
/// <param name="Cage">The new control positions with the original oriented quad indices.</param>
/// <param name="Symmetry">The verified sector map, including the fixed controls.</param>
/// <param name="Kept">Which inputs supplied the result. All are kept for an average.</param>
/// <param name="Report">Counts and extrema measured against the source cage.</param>
public sealed partial record FormCircularProjection3d(FormControlCage3d Cage, FormCircularSymmetry3d Symmetry,
    ImmutableArray<bool> Kept, FormCircularReport Report);

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Finds rotating copies by face layout and makes their controls repeat exactly by sector.</summary>
    /// <param name="cage">The uncreased, oriented quad cage.</param>
    /// <param name="point">A point on the axis in cage coordinates.</param>
    /// <param name="direction">The positive direction of the axis, of finite length above 1e-9.</param>
    /// <param name="sectors">Number of equal turns, from two through 64.</param>
    /// <param name="projection">The repeated cage and correspondence on success, otherwise null.</param>
    /// <param name="refusal">The available evidence for a refusal.</param>
    /// <param name="sectorControl">Control naming the sector to keep. Null averages every copy.</param>
    /// <param name="tolerance">Reporting threshold from 0 through 10. It affects only the two report counts.</param>
    /// <returns>The completion or first refusal status.</returns>
    /// <remarks>The primary pairing budget is 200 million search units. A refused sector count has
    /// a separate five-million-unit survey. The fold check tests face orientation, edges across the
    /// axis and axis crossings through faces. Copies may overlap away from the axis.</remarks>
    public static FormCircularProjectionStatus Project(FormControlCage3d cage, Point3d point, Vector3d direction, int sectors,
        out FormCircularProjection3d? projection, out FormCircularRefusal refusal, int? sectorControl = null, double tolerance = .01)
    {
        ArgumentNullException.ThrowIfNull(cage);
        projection = null;
        refusal = default;
        if (tolerance is not (>= 0 and <= 10) || !TryReadAxis(cage, point, direction, sectors, out var nearest, out var unit))
            return FormCircularProjectionStatus.InvalidInput;

        var count = cage.Controls.Length;
        var axis = new FormCircularSymmetry3d(nearest, unit, sectors, Enumerable.Range(0, count).ToArray(), new int[cage.Faces.Length]);
        // Validate the cage with the identity correspondence before traversing oriented fans.
        if (!axis.MatchFaces(cage.Faces))
            return FormCircularProjectionStatus.InvalidInput;
        if (sectorControl is { } selected && (uint)selected >= (uint)count)
            return FormCircularProjectionStatus.NoControl;
        if (!axis.Surrounded(cage.Controls))
            return FormCircularProjectionStatus.AxisMisses;

        var layout = new Layout(cage, axis);
        var fit = new Search(layout, axis, new(200_000_000)).Pair();
        if (fit == Fit.Limit)
            return FormCircularProjectionStatus.TooMuchWork;
        if (fit != Fit.Found)
        {
            refusal = new(FittingSectors: axis.FittingSectors(layout, fit == Fit.Layout));
            return FormCircularProjectionStatus.NotRepeated;
        }
        if (!axis.HasValidOrbits())
            return FormCircularProjectionStatus.NotRepeated;

        var keep = new bool[count];
        if (sectorControl is { } picked)
        {
            if (axis._partners[picked] == picked || layout.Main.Places[picked].Radius <= OnAxis)
                return FormCircularProjectionStatus.NoSector;
            axis.KeepSector(layout, picked, keep);
        }
        else
            Array.Fill(keep, true);

        var unresolved = axis.Settle(layout, keep, out var points);
        if (unresolved > 0)
        {
            refusal = new(unresolved);
            return FormCircularProjectionStatus.OnAxis;
        }
        if (axis.Folds(layout, points))
            return FormCircularProjectionStatus.Folded;
        var result = new FormControlCage3d(points, layout.Faces);
        // Later operations recover the partners after rebuilding the cage.
        // Refuse where the new positions no longer identify that correspondence.
        if (!TryDerive(result, nearest, unit, sectors, out var saved) || !axis.Partners.SequenceEqual(saved.Partners))
            return FormCircularProjectionStatus.AmbiguousControls;
        projection = new(result, axis, [.. keep], axis.Measure(layout.Controls, points, tolerance));
        return FormCircularProjectionStatus.Success;
    }

    private static double Distance(Point3d a, Point3d b) => Math.Sqrt(a.OffsetFrom(b).LengthSquared);

    private static double Wrap(double value)
    {
        var t = value % Math.Tau;
        return t < 0 ? t + Math.Tau : t;
    }

    private Point3d Foot(Point3d p, Point3d origin) => origin.Along(Direction, Direction.Dot(p.OffsetFrom(origin)));

    private double Angle(Point3d p, Point3d origin)
    {
        var x = Direction.Cross(Math.Abs(Direction.X) < .9 ? new(1, 0, 0) : new Vector3d(0, 1, 0));
        x = x.Divide(Math.Sqrt(x.LengthSquared));
        var arm = p.OffsetFrom(origin);
        return Math.Atan2(arm.Dot(Direction.Cross(x)), arm.Dot(x));
    }

    private Vector3d TurnVector(Vector3d v, int steps)
    {
        if (steps == 0 || steps == Sectors)
            return v;
        var (sin, cos) = Math.SinCos(Math.Tau * steps / Sectors);
        return v.Scale(cos).Add(Direction.Cross(v).Scale(sin)).Add(Direction.Scale(Direction.Dot(v) * (1 - cos)));
    }

    private bool Surrounded(ReadOnlySpan<Point3d> controls)
    {
        var angles = new List<double>();
        foreach (var p in controls)
            if (Distance(p, Foot(p, Point)) > OnAxis)
                angles.Add(Angle(p, Point));
        if (angles.Count == 0)
            return false;
        angles.Sort();
        for (var i = 0; i < angles.Count; i++)
        {
            var next = i + 1 < angles.Count ? angles[i + 1] : angles[0] + Math.Tau;
            if (next - angles[i] >= Math.PI)
                return false;
        }
        return true;
    }

    private ImmutableArray<int>? FittingSectors(Layout layout, bool byLayout)
    {
        var budget = new SearchBudget(5_000_000);
        var options = ImmutableArray.CreateBuilder<int>();
        var excluded = new List<int>();
        if (byLayout)
            excluded.Add(Sectors);
        for (var n = 2; n <= 64; n++)
        {
            if (n == Sectors || excluded.Any(count => n % count == 0))
                continue;
            var alternative = new FormCircularSymmetry3d(Point, Direction, n, new int[_partners.Length], new int[_faceImages.Length]);
            switch (new Search(layout, alternative, budget).Pair())
            {
                case Fit.Found:
                    options.Add(n);
                    break;
                case Fit.Layout:
                    excluded.Add(n);
                    break;
                case Fit.Limit:
                    return null;
            }
        }
        return options.ToImmutable();
    }

    private void KeepSector(Layout layout, int picked, bool[] kept)
    {
        var middle = layout.Main.Places[picked].Angle + 1e-9;
        var ranks = Array.ConvertAll(layout.Main.Places, place => Math.Abs(Wrap(place.Angle - middle + Math.PI) - Math.PI));
        var taken = new bool[kept.Length];
        var all = new SortedSet<(double Distance, int Id)>();
        for (var id = 0; id < kept.Length; id++)
        {
            taken[id] = kept[id] = _partners[id] == id;
            all.Add((ranks[id], id));
        }
        var frontier = new SortedSet<(double Distance, int Id)> { (0, picked) };
        // Follow edges before filling in distant components. The positive
        // angular bias breaks ties at half a sector in favour of the next copy.
        while (frontier.Count != 0 || all.Count != 0)
        {
            var pending = frontier.Count != 0 ? frontier : all;
            var key = pending.Min;
            pending.Remove(key);
            var id = key.Id;
            if (taken[id])
                continue;
            kept[id] = true;
            foreach (var copy in GetOrbit(id))
                taken[copy] = true;
            foreach (var next in layout.Neighbours[id])
                frontier.Add((ranks[next], next));
        }
    }

    private int Settle(Layout layout, bool[] kept, out Point3d[] positions)
    {
        var controls = layout.Controls;
        var result = new Point3d[controls.Length];
        positions = result;
        var placed = new bool[controls.Length];
        var seen = new bool[controls.Length];
        var strays = new List<int[]>();
        for (var id = 0; id < controls.Length; id++)
        {
            if (seen[id])
                continue;
            var orbit = GetOrbit(id);
            foreach (var copy in orbit)
                seen[copy] = true;
            if (orbit.Length == 1)
            {
                Spread(orbit, Foot(controls[id], Point));
                continue;
            }
            var first = Array.FindIndex(orbit, i => kept[i]);
            if (first > 0)
                orbit = GetOrbit(orbit[first]);
            var sum = new Vector3d();
            var authored = 0;
            for (var k = 0; k < orbit.Length; k++)
            {
                var copy = orbit[k];
                if (kept[copy])
                {
                    sum = sum.Add(Turn(controls[copy], Sectors - k).OffsetFrom(default));
                    authored++;
                }
            }
            var mean = sum.Divide(authored).AsPoint();
            if (Away(mean))
                Spread(orbit, mean);
            else
                strays.Add(orbit);
        }

        // Try already placed neighbours first. A failed group may gain a
        // neighbour later in this pass, or from a different shell on the next.
        while (strays.Count > 0)
        {
            var count = strays.Count;
            strays.RemoveAll(Place);
            if (count == strays.Count)
                break;
        }
        return strays.Count;

        bool Away(Point3d point) => Distance(point, Foot(point, Point)) > PartnerTolerance;

        void Spread(int[] orbit, Point3d first)
        {
            for (var k = 0; k < orbit.Length; k++)
            {
                result[orbit[k]] = Turn(first, k);
                placed[orbit[k]] = true;
            }
        }

        bool Place(int[] orbit)
        {
            var steps = new List<Vector3d>();
            for (var k = 0; k < Sectors; k++)
            {
                steps.Clear();
                foreach (var neighbour in layout.Neighbours[orbit[0]])
                {
                    if (_partners[neighbour] == neighbour || !placed[neighbour])
                        continue;
                    var copy = neighbour;
                    for (var i = 0; i < k; i++)
                        copy = _partners[copy];
                    steps.Add(result[neighbour].OffsetFrom(Turn(controls[copy], Sectors - k)));
                }
                if (steps.Count == 0)
                    continue;

                // Use a move already made by a neighbour, minimizing summed
                // distances to all others. The lower neighbour ID wins ties.
                var best = double.PositiveInfinity;
                var by = new Vector3d();
                foreach (var step in steps)
                {
                    var sum = 0d;
                    foreach (var other in steps)
                        sum += Math.Sqrt(step.Subtract(other).LengthSquared);
                    if (sum < best)
                        (best, by) = (sum, step);
                }
                var candidate = Turn(controls[orbit[k]], Sectors - k).Along(by, 1);
                if (Away(candidate))
                {
                    Spread(orbit, candidate);
                    return true;
                }
            }
            return false;
        }
    }

    private bool Folds(Layout layout, Point3d[] points)
    {
        var original = layout.Controls;
        foreach (var face in layout.Faces)
        {
            var copy = face;
            var area = Area(points, face);
            var over = true;
            for (var i = 0; i < Sectors; i++)
            {
                var normal = TurnVector(Area(original, copy), Sectors - i);
                if (normal.Dot(area) >= 0)
                {
                    over = false;
                    break;
                }
                copy = new(_partners[copy.A], _partners[copy.B], _partners[copy.C], _partners[copy.D]);
            }
            var orbit = GetOrbit(face.A);
            if (over && !(Sectors == 4 && orbit.Length == 4 && orbit.All(i => Contains(face, i))))
                return true;

            var clear = true;
            var sum = 0d;
            var own = true;
            for (var i = 0; i < 4; i++)
            {
                var a = points[face[i]];
                var b = points[face[(i + 1) % 4]];
                var start = a.OffsetFrom(Foot(a, Point));
                var end = b.OffsetFrom(Foot(b, Point));
                var arc = Wrap(Angle(b, Point) - Angle(a, Point) + Math.PI) - Math.PI;
                if (Sectors > 2 && Math.Sqrt(Math.Min(start.LengthSquared, end.LengthSquared)) > PartnerTolerance &&
                    Math.Abs(arc) > Math.PI * .75)
                    return true;
                var edge = end.Subtract(start);
                var t = edge.LengthSquared > 0 ? Math.Clamp(-start.Dot(edge) / edge.LengthSquared, 0, 1) : 0;
                clear &= Math.Sqrt(start.Add(edge.Scale(t)).LengthSquared) > PartnerTolerance;
                sum += arc;
                own &= Contains(face, _partners[face[i]]);
            }
            if (clear && Math.Abs(sum) > Math.PI && !own)
                return true;
        }
        return false;

        static bool Contains(CageQuad face, int id) => id == face.A || id == face.B || id == face.C || id == face.D;

        static Vector3d Area(Point3d[] controls, CageQuad face)
        {
            var start = controls[face.A];
            var diagonal = controls[face.C].OffsetFrom(start);
            return controls[face.B].OffsetFrom(start).Cross(diagonal)
                .Add(diagonal.Cross(controls[face.D].OffsetFrom(start))).Scale(.5);
        }
    }

    private FormCircularReport Measure(Point3d[] before, Point3d[] after, double tolerance)
    {
        var fixedCount = 0;
        var moved = 0;
        var mismatched = 0;
        var largest = 0d;
        var deviation = 0d;
        for (var i = 0; i < before.Length; i++)
        {
            if (_partners[i] == i)
                fixedCount++;
            var by = Distance(before[i], after[i]);
            var gap = Distance(Turn(before[i], 1), before[_partners[i]]);
            if (by > tolerance)
                moved++;
            if (gap > tolerance)
                mismatched++;
            largest = Math.Max(largest, by);
            deviation = Math.Max(deviation, gap);
        }
        var groups = (before.Length - fixedCount) / Sectors;
        return new(groups, fixedCount, moved, largest, mismatched, deviation);
    }
}
