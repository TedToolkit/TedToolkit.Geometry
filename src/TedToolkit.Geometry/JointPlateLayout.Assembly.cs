// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-frames/src/ops/frame_joint_plate.rs::joint, layout and side_packers.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The picked face recentered at the joint and the member axes in input order.</summary>
/// <remarks>Each world-to-local transform gives the coordinates for measuring one member body.</remarks>
public sealed record JointPlateJoint(Frame3d Frame, ImmutableArray<JointPlateAxes> Axes);

/// <summary>Section data and measured extents of a rectangular tube aligned with the plate in member coordinates, in millimetres.</summary>
/// <param name="Bounds">Exact local body bounds, with X along the member and Z normal to the plate.</param>
/// <param name="Width">First outside section dimension.</param>
/// <param name="Height">Second outside section dimension.</param>
/// <param name="OuterRadius">Outside corner radius of the section.</param>
/// <param name="Reach">Requested plate reach along this member, before fitting holes.</param>
public readonly record struct JointPlateMeasurement(Bounds3d Bounds, double Width, double Height, double OuterRadius, double Reach);

/// <summary>Outline, plate and drilling choices for one frame joint. Distances are in millimetres.</summary>
/// <param name="Thickness">Positive plate thickness.</param>
/// <param name="BothSides">Place a second plate below the lowest member.</param>
/// <param name="Arc">Request circular edges between covered member ends.</param>
/// <param name="Setback">Inset of the outside edges.</param>
/// <param name="Cutback">Requested corner cut depth.</param>
/// <param name="Holes">Hole lines within each flat face, or null for an undrilled plate.</param>
/// <param name="FitHoles">Optional positive number of holes to seek on each member by varying the reaches.</param>
public sealed record JointPlateSettings(double Thickness, bool BothSides = false, bool Arc = false, double Setback = 0,
    double Cutback = 0, JointPlateHoleSpec? Holes = null, int? FitHoles = null);

/// <summary>A plate or packer section with its plane and signed extrusion limits along the plane normal.</summary>
public sealed record JointPlateSlab(Frame3d Plane, PlanarProfileRegion Region, double From, double To);

/// <summary>Extrusion profiles, packer ownership and hole placement results for a measured frame joint.</summary>
/// <param name="Plates">Near plate first, followed by the optional far plate.</param>
/// <param name="Packers">Packers between the top of a member and the near plate.</param>
/// <param name="FarPackers">Packers between the far plate and the bottom of a member.</param>
/// <param name="Thin">Near gaps too thin for a packer in member order.</param>
/// <param name="FarThin">Far gaps too thin for a packer in member order.</param>
/// <param name="ArcRefused">The common circle could not be used.</param>
/// <param name="CutbackLimited">A short edge limited a corner cut.</param>
/// <param name="Short">Indices of members short of the requested count after fitting.</param>
/// <param name="Bare">Indices of members with hole lines but no placed holes.</param>
/// <param name="Reaches">Final plate reaches in member order.</param>
public sealed record JointPlateAssembly(ImmutableArray<JointPlateSlab> Plates,
    ImmutableArray<(int Member, JointPlateSlab Slab)> Packers, ImmutableArray<(int Member, JointPlateSlab Slab)> FarPackers,
    ImmutableArray<(int Member, double Gap)> Thin, ImmutableArray<(int Member, double Gap)> FarThin, bool ArcRefused,
    bool CutbackLimited, ImmutableArray<int> Short, ImmutableArray<int> Bare, ImmutableArray<double> Reaches);

public static partial class JointPlateLayout
{
    /// <summary>Projects the member lines onto a selected face and checks that their finite spans meet the joint.</summary>
    /// <exception cref="ArgumentException">The face or lines are invalid, or the members fail to meet at one point.</exception>
    public static JointPlateJoint CreateJoint(Frame3d face, ReadOnlySpan<LineSegment3d> lines)
    {
        var frame = GetJointFrame(face, lines);
        var axes = ImmutableArray.CreateBuilder<JointPlateAxes>(lines.Length);
        foreach (var line in lines)
            axes.Add(GetMemberAxes(frame, line));
        return new(frame, axes.MoveToImmutable());
    }

    /// <summary>Fits the plate to the measured bodies and cuts the same holes through the plates and their packers.</summary>
    /// <remarks>All member indices are zero-based. Packer regions retain the original joint frame.
    /// The plates share a profile and use outward extrusion ranges on their own support planes.</remarks>
    /// <exception cref="ArgumentException">The measurements, settings or layout are invalid.</exception>
    /// <exception cref="NotSupportedException">A section is turned off square or the planar material cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static JointPlateAssembly CreateLayout(JointPlateJoint joint, ReadOnlySpan<JointPlateMeasurement> measured,
        JointPlateSettings settings, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(joint);
        ArgumentNullException.ThrowIfNull(settings);
        cancellationToken.ThrowIfCancellationRequested();
        if (joint.Axes.IsDefault || measured.Length != joint.Axes.Length || measured.Length is < 2 or > 6)
            throw new ArgumentException("Supply one measured body per member line in a joint of two to six members.", nameof(measured));

        var members = new JointPlateMember[measured.Length];
        for (var i = 0; i < measured.Length; i++)
        {
            var body = measured[i];
            members[i] = MeasureMember(joint.Axes[i], body.Bounds, body.Width, body.Height, body.OuterRadius, body.Reach);
        }
        var levels = GetLevels(members, settings.Thickness);
        if (settings.Holes is { Band: not JointPlateHoleBand.Flat })
            throw new ArgumentException("Frame joint hole lines must lie on the flat part of the section.", nameof(settings));

        int[] shortMembers = [];
        if (settings.FitHoles is { } goal)
        {
            if (goal < 1 || settings.Holes is not { } spec)
                throw new ArgumentException("Fitting requires a hole pattern and a positive count.", nameof(settings));
            var counts = new int[members.Length];
            Array.Fill(counts, goal);
            var fit = FitReaches(members, spec, counts, settings.Arc, settings.Setback, settings.Cutback);
            for (var i = 0; i < members.Length; i++)
                members[i] = members[i] with { Reach = fit.Reaches[i] };
            shortMembers = fit.Short;
        }

        cancellationToken.ThrowIfCancellationRequested();
        var outline = CreateOutline(members, settings.Arc, settings.Setback, settings.Cutback);
        var boundary = outline.Boundary;
        var plate = new PlanarProfileRegion(boundary, []);
        var bare = ImmutableArray.CreateBuilder<int>();
        if (settings.Holes is { } drill)
        {
            var holes = PlaceHoles(members, boundary, drill);
            for (var i = 0; i < members.Length; i++)
                if (!holes.Any(h => h.Member == i))
                    bare.Add(i);
            plate = CreatePlateRegion(boundary, holes, drill.Diameter);
        }

        var circles = plate.Holes.Select(hole => new PlanarProfileRegion(hole, [])).ToArray();
        var plates = ImmutableArray.CreateBuilder<JointPlateSlab>();
        plates.Add(PlateAt(levels.Top, levels.NearPlate));
        var packers = SidePackers(levels.NearGaps, true);
        ImmutableArray<(int, JointPlateSlab)> farPackers = [];
        ImmutableArray<(int, double)> farThin = [];
        if (settings.BothSides)
        {
            plates.Add(PlateAt(levels.Bottom, levels.FarPlate));
            farPackers = SidePackers(levels.FarGaps, false);
            farThin = [.. GetThinGaps(levels.FarGaps)];
        }
        return new(plates.ToImmutable(), packers, farPackers, [.. GetThinGaps(levels.NearGaps)], farThin,
            outline.ArcRefused, outline.CutbackLimited, [.. shortMembers], bare.ToImmutable(), [.. members.Select(m => m.Reach)]);

        JointPlateSlab PlateAt(double height, (double Start, double End) range) =>
            new(Lift(joint.Frame, height), plate, range.Start, range.End);

        ImmutableArray<(int, JointPlateSlab)> SidePackers(IReadOnlyList<double> gaps, bool near)
        {
            var result = ImmutableArray.CreateBuilder<(int, JointPlateSlab)>();
            var distances = gaps.ToArray();
            for (var i = 0; i < members.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var member = members[i];
                var pieces = new List<PlanarProfileRegion>();
                foreach (var piece in GetPackerRegion(members, i, distances, boundary))
                    if (TrimPacker(piece, member) is { } loop)
                        pieces.Add(new(loop, []));
                if (pieces.Count == 0)
                    continue;

                // An empty subtraction returns the original pieces, including
                // their shared edges. Put the first one on its own side to unite them.
                var stock = pieces.ToArray();
                var regions = circles.Length == 0
                    ? PlanarProfileBoolean.Combine(stock.AsSpan(0, 1), stock.AsSpan(1), PlanarBooleanOperation.Union, 1e-7, cancellationToken)
                    : PlanarProfileBoolean.Combine(stock, circles, PlanarBooleanOperation.Difference, 1e-7, cancellationToken);
                var from = near ? member.Top : levels.Bottom;
                var to = near ? levels.Top : member.Bottom;
                foreach (var region in regions)
                    result.Add((i, new(joint.Frame, region, from, to)));
            }
            return result.ToImmutable();
        }
    }
}
