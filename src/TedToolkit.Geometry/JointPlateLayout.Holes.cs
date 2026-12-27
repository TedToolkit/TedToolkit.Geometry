// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-frames/src/joint_plate.rs::centred, down, staggered, holes and fit_reaches.

namespace TedToolkit.Geometry;

/// <summary>The member width available for each hole line.</summary>
public enum JointPlateHoleBand
{
    /// <summary>Keep the hole circle within the flat face.</summary>
    Flat,
    /// <summary>Keep it within the full member width.</summary>
    Whole,
    /// <summary>Keep the centre at least the chosen inset from either side.</summary>
    WholeLess,
}

/// <summary>A member's hole pattern. All distances are in millimetres.</summary>
/// <param name="Diameter">Hole diameter, at least 1.</param>
/// <param name="Edge">Minimum centre distance to the plate boundary and the member ends.</param>
/// <param name="Pitch">Spacing along a line, at least the hole diameter.</param>
/// <param name="EndClearance">Minimum centre distance to the other member bodies.</param>
/// <param name="Gauge">Distance between two lines, or null for one line on the member axis.</param>
/// <param name="Staggered">Offset the second line by half a pitch relative to the first line placed.</param>
/// <param name="Band">The side constraint for the centres.</param>
/// <param name="SideInset">Additional side distance used by the whole-width-minus-inset band.</param>
public readonly record struct JointPlateHoleSpec(double Diameter, double Edge, double Pitch, double EndClearance,
    double? Gauge = null, bool Staggered = false, JointPlateHoleBand Band = JointPlateHoleBand.Flat, double SideInset = 0);

/// <summary>A hole centre and its coordinates along the supporting member.</summary>
/// <param name="Center">The centre in the plate plane.</param>
/// <param name="Member">Zero-based input member index.</param>
/// <param name="Along">Distance from the joint along the member.</param>
/// <param name="Across">Signed distance to the left of the member's real axis.</param>
public readonly record struct JointPlateHole(Point2d Center, int Member, double Along, double Across);

public static partial class JointPlateLayout
{
    /// <summary>Maximum holes placed in one continuous run of a hole line.</summary>
    public const int MaximumHolesPerRun = 60;

    private const double HoleStep = .5;
    private const double ReachIncrement = 5;

    /// <summary>Places one or two lines of holes on each member in input order.</summary>
    /// <param name="members">Two to six members in the plate frame, optionally clipped at their measured body ends.</param>
    /// <param name="boundary">A simple outline of lines and arcs.</param>
    /// <param name="spec">Hole spacing, clearances and line pattern.</param>
    /// <returns>Members in input order and centres in placement order within a member.</returns>
    /// <remarks>Through members ignore branches. Each branch uses only its farthest run on each line.
    /// Grid samples locate the runs, then every placed centre is checked again. The caller checks
    /// the spacing between circles when creating the plate region.</remarks>
    /// <exception cref="ArgumentException">The members, boundary or hole specification are invalid.</exception>
    public static JointPlateHole[] PlaceHoles(ReadOnlySpan<JointPlateMember> members, PlanarProfileLoop boundary,
        JointPlateHoleSpec spec)
    {
        ValidateMembers(members);
        ValidateHoleSpec(spec);
        ValidateBoundary(boundary);

        var holes = new List<JointPlateHole>();
        for (var i = 0; i < members.Length; i++)
        {
            var member = members[i];
            var others = new List<JointPlateStrip>(members.Length - 1);
            for (var j = 0; j < members.Length; j++)
                if (j != i && (members[j].Through || !member.Through))
                    others.Add(members[j].Strip);
            PlaceMemberHoles(i, member, boundary, spec, [.. others], holes);
        }
        return [.. holes];
    }

    private static void ValidateHoleSpec(JointPlateHoleSpec spec)
    {
        var gauge = spec.Gauge ?? 1;
        if (!(spec.Diameter >= MinimumHole && spec.Pitch >= spec.Diameter && double.IsFinite(spec.Pitch) &&
            spec.Edge >= 0 && double.IsFinite(spec.Edge) && spec.EndClearance >= 0 && double.IsFinite(spec.EndClearance) &&
            gauge > 0 && double.IsFinite(gauge) && (spec.Gauge.HasValue || !spec.Staggered) &&
            spec.Band is JointPlateHoleBand.Flat or JointPlateHoleBand.Whole or JointPlateHoleBand.WholeLess &&
            spec.SideInset >= 0 && double.IsFinite(spec.SideInset)))
            throw new ArgumentException("Invalid joint plate hole dimensions or pattern.", nameof(spec));
    }

    private static void PlaceMemberHoles(int index, JointPlateMember member, PlanarProfileLoop boundary,
        JointPlateHoleSpec spec, JointPlateStrip[] others, List<JointPlateHole> holes)
    {
        var strip = member.Strip;
        var width = member.Width;
        var band = spec.Band switch
        {
            JointPlateHoleBand.Flat => .5 * (member.Flat - spec.Diameter),
            JointPlateHoleBand.Whole => .5 * (width - spec.Diameter),
            _ => .5 * width - spec.SideInset,
        };
        var across = .5 * (spec.Gauge ?? 0);
        if (across > band + DistanceEpsilon)
            return;

        var reach = member.Reach + width;
        var low = member.Through ? -reach : Math.Max(0, member.Start + spec.Edge);
        var high = reach;
        if (member.HasBodyEnds)
        {
            if (member.Through)
                low = Math.Max(low, member.Start + spec.Edge);
            high = Math.Min(high, member.End - spec.Edge);
        }
        if (low > high)
            return;
        var samples = (int)Math.Floor((high - low) / HoleStep + DistanceEpsilon) + 1;
        var first = Runs(across);
        if (spec.Gauge is null)
        {
            foreach (var span in first)
                Fill(span, across);
            return;
        }

        var second = Runs(-across);
        if (spec.Staggered)
        {
            // A tie puts the positive offset first. Runs are ordered by the
            // sample clock, including when their total lengths are both zero.
            if (first.Sum(s => s.End - s.Start) > second.Sum(s => s.End - s.Start))
                (first, second, across) = (second, first, -across);
            Stagger();
        }
        else if (member.Through)
        {
            foreach (var a in first)
            foreach (var b in second)
            {
                var start = Math.Max(a.Start, b.Start);
                var end = Math.Min(a.End, b.End);
                if (end < start)
                    continue;
                var stations = HoleStations((start, end), spec.Pitch, true);
                Place(across, stations);
                Place(-across, stations);
            }
        }
        else if (first.Length != 0 && second.Length != 0)
        {
            var top = Math.Min(first[0].End, second[0].End);
            Fill((first[0].Start, top), across);
            Fill((second[0].Start, top), -across);
        }
        else
        {
            foreach (var span in first)
                Fill(span, across);
            foreach (var span in second)
                Fill(span, -across);
        }

        (double Start, double End)[] Runs(double offset)
        {
            var runs = HoleRuns(strip, offset, low, HoleStep, samples, boundary, spec.Edge, others, spec.EndClearance);
            return !member.Through && runs.Length > 1 ? [runs[^1]] : runs;
        }

        void Place(double offset, double[] stations)
        {
            foreach (var along in stations)
            {
                var center = StripPoint(strip, along, offset);
                if (HolePointValid(center, boundary, spec.Edge, others, spec.EndClearance))
                    holes.Add(new(center, index, along, offset));
            }
        }

        void Fill((double Start, double End) span, double offset) =>
            Place(offset, HoleStations(span, spec.Pitch, member.Through));

        void Stagger()
        {
            // Retain the proposed stations even when a centre is subsequently
            // dropped by its final clearance test. These set the phase.
            var anchors = new List<double>();
            var bases = new double[first.Length];
            for (var k = 0; k < first.Length; k++)
            {
                var row = HoleStations(first[k], spec.Pitch, member.Through);
                Place(across, row);
                anchors.AddRange(row);
                bases[k] = Math.Min(row[0], row[^1]) + .5 * spec.Pitch;
            }
            if (anchors.Count == 0)
            {
                foreach (var span in second)
                    Fill(span, -across);
                return;
            }

            anchors.Sort();
            foreach (var span in second)
            {
                // A negative overlap measures the separation. Keep the first
                // (lower) station when two proposed runs tie.
                var overlap = double.NegativeInfinity;
                var phase = 0d;
                for (var k = 0; k < first.Length; k++)
                {
                    var length = Math.Min(first[k].End, span.End) - Math.Max(first[k].Start, span.Start);
                    if (length > overlap)
                        (overlap, phase) = (length, bases[k]);
                }

                var start = phase + spec.Pitch * Math.Ceiling((span.Start - DistanceEpsilon - phase) / spec.Pitch);
                var kept = new List<double>();
                for (var k = 0; k < MaximumHolesPerRun; k++)
                {
                    var station = start + k * spec.Pitch;
                    if (!(station <= span.End + DistanceEpsilon))
                        break;
                    var next = anchors.BinarySearch(station);
                    if (next < 0)
                        next = ~next;
                    var minimum = .5 * spec.Pitch - DistanceEpsilon;
                    if ((next == 0 || station - anchors[next - 1] >= minimum) &&
                        (next == anchors.Count || anchors[next] - station >= minimum))
                        kept.Add(station);
                }
                Place(-across, [.. kept]);
            }
        }
    }

    private static double[] HoleStations((double Start, double End) span, double pitch, bool through)
    {
        if (through)
        {
            // Cap before selecting the first station so a full run stays centred.
            var n = (int)Math.Min(MaximumHolesPerRun, Math.Floor((span.End - span.Start) / pitch + DistanceEpsilon) + 1);
            var start = .5 * (span.Start + span.End) - .5 * (n - 1) * pitch;
            var centers = new double[n];
            for (var i = 0; i < n; i++)
                centers[i] = start + i * pitch;
            return centers;
        }
        var run = new List<double>();
        for (var i = 0; i < MaximumHolesPerRun; i++)
        {
            var station = span.End - i * pitch;
            if (!(station >= span.Start - DistanceEpsilon))
                break;
            run.Add(station);
        }
        return [.. run];
    }

    /// <summary>Fits member reaches in 5 mm steps, then reports the members still missing holes.</summary>
    /// <param name="members">Two to six measured members in placement order.</param>
    /// <param name="holes">Hole placement rules applied to each trial outline.</param>
    /// <param name="counts">One requested hole count per member, from zero to 60.</param>
    /// <param name="arc">Try to draw all closed gaps with a common arc.</param>
    /// <param name="setback">Inset of exposed edges in millimetres.</param>
    /// <param name="cutback">Setback of convex corner cuts in millimetres.</param>
    /// <returns>The fitted reaches and the zero-based indices short on the final plate, in ascending order.</returns>
    /// <remarks>After two ordered passes, each member still short is fitted once more.
    /// Refused intermediate layouts contribute zero holes.</remarks>
    /// <exception cref="ArgumentException">The initial layout is invalid, the counts do not match or a count is out of range.</exception>
    public static (double[] Reaches, int[] Short) FitReaches(ReadOnlySpan<JointPlateMember> members,
        JointPlateHoleSpec holes, ReadOnlySpan<int> counts, bool arc = false, double setback = 0, double cutback = 0)
    {
        _ = PlaceHoles(members, CreateOutline(members, arc, setback, cutback).Boundary, holes);
        if (counts.Length != members.Length)
            throw new ArgumentException("Supply one requested hole count per member.", nameof(counts));
        foreach (var count in counts)
            if (count is < 0 or > MaximumHolesPerRun)
                throw new ArgumentOutOfRangeException(nameof(counts));

        var fitted = members.ToArray();
        for (var pass = 0; pass < 2; pass++)
            for (var i = 0; i < counts.Length; i++)
                Climb(i, counts[i]);
        for (var i = 0; i < counts.Length; i++)
            if (Count(i) < counts[i])
                Climb(i, counts[i]);

        var shortfalls = new List<int>();
        for (var i = 0; i < counts.Length; i++)
            if (Count(i) < counts[i])
                shortfalls.Add(i);
        return (Array.ConvertAll(fitted, member => member.Reach), [.. shortfalls]);

        int Count(int index)
        {
            try
            {
                var outline = CreateOutline(fitted, arc, setback, cutback);
                return PlaceHoles(fitted, outline.Boundary, holes).Count(h => h.Member == index);
            }
            catch (ArgumentException)
            {
                return 0;
            }
        }

        void Climb(int i, int goal)
        {
            var member = fitted[i];
            var reach = Up(member.Width);
            var cap = member.HasBodyEnds ? Math.Max(Up(Math.Max(member.End, -member.Start)), reach) : MaximumReach;
            Set(reach);
            for (var attempt = 0; attempt < 75 && reach < cap && Count(i) < goal; attempt++)
            {
                reach = Math.Min(reach + 20, cap);
                Set(reach);
            }
            if (Count(i) < goal)
                return;
            for (var step = 0; step < 4 && reach - ReachIncrement >= member.Width; step++)
            {
                Set(reach - ReachIncrement);
                if (Count(i) < goal)
                {
                    Set(reach);
                    break;
                }
                reach -= ReachIncrement;
            }

            void Set(double value) => fitted[i] = member with { Reach = value };
        }

        static double Up(double value) => Math.Min(MaximumReach, Math.Ceiling(value / ReachIncrement) * ReachIncrement);
    }
}
