// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{place,partners,levers},
// feature-forms/src/pull.rs::partner_targets and solidcore-forms/src/form_limit.rs::moved_faces.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A clearance correction whose candidate was discarded.</summary>
/// <param name="LargestRaise">Largest proposed increase of an offset, in millimetres.</param>
/// <param name="Least">Unfavourable measured distance, or null for a sheet crossing or unavailable measurement.</param>
public readonly record struct FormPullTrial(double LargestRaise, double? Least);

/// <summary>The proposed single-cage edit and the clearance measured on the resulting limit surface.</summary>
/// <param name="Cage">The accepted control cage, in the input frame.</param>
/// <param name="Positions">Final controls or evaluated points for the leaders, in landing order.</param>
/// <param name="Region">Ascending face IDs whose support includes a touched control or a partner.</param>
/// <param name="Affected">Final clearance above that region. Null if the measurement failed.</param>
/// <param name="Rest">Independent result elsewhere. Null if the region covered the cage or this measurement failed.</param>
/// <param name="Rounds">Whole-region search rounds attempted, including discarded proposals.</param>
/// <param name="Raised">Number of retained raises larger than 1e-9 mm.</param>
/// <param name="LargestRaise">Largest such raise, or zero when none was retained.</param>
/// <param name="Looks">Total cell and point queries spent on checks, search and verification.</param>
/// <param name="Tried">An increase refused by a sheet crossing or a failed clearance check, if any.</param>
public sealed record FormPullFit(FormControlCage3d Cage, ImmutableArray<FormControlMove> Positions,
    ImmutableArray<int> Region, FormPullClearance? Affected, FormPullClearance? Rest, int Rounds,
    int Raised, double LargestRaise, int Looks, FormPullTrial? Tried);

public static partial class FormTargetPull
{
    /// <summary>Fits successful landings on a base Form and checks the complete surface affected by the edit.</summary>
    /// <param name="body">Exact target geometry in the cage frame.</param>
    /// <param name="cage">Original unconstrained quad cage, before any of the supplied moves.</param>
    /// <param name="landed">Distinct successful landings in pick order. Use one leader per circular orbit.</param>
    /// <param name="offset">Original signed offset in mm, from −1,000 to 1,000. Sheets require nonnegative offsets.</param>
    /// <param name="surfaceLevels">Null for control placement. Use zero through four for preview subdivisions
    /// before fitting limit points. A surface fit permits 256 points including partners and four million
    /// point-triangle pairs.</param>
    /// <param name="fit">The proposed cage and its measurements on success, otherwise null.</param>
    /// <param name="directions">Original pull lines in landing order. Empty or null entries use nearest offsets.</param>
    /// <param name="correct">Try to raise points after a broken or work-limited initial proof.</param>
    /// <param name="symmetry">Optional checked circular symmetry of the original cage.</param>
    /// <param name="creases">Authored edge constraints used by the preview and clearance evaluator.</param>
    /// <param name="cornerSharpness">One sharpness per control or empty.</param>
    /// <param name="cancellationToken">Cancels before publishing an edit.</param>
    /// <returns>True when the original fit succeeds, including fits with broken or unproven clearance.
    /// Only a kept answer certifies the corresponding region within 0.005 mm.</returns>
    /// <remarks>The caller supplies reachable, unlocked landings after the initial wall and side checks.
    /// All trials refit the original controls. A correction that crosses a sheet or still fails a measurement
    /// is dropped. A measured trial with inconclusive bounds stays. The affected region and its complement
    /// share one query budget. Use a common model frame and a plain cage without a hierarchy, surface
    /// matching, profile, fixed rim or external edit constraints.</remarks>
    /// <exception cref="ArgumentException">An input target or authored constraint is invalid.</exception>
    /// <exception cref="ArithmeticException">An intervening sheet hit could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryFitLandings(Brep body, FormControlCage3d cage, ReadOnlySpan<FormControlMove> landed,
        double offset, int? surfaceLevels, [NotNullWhen(true)] out FormPullFit? fit, ReadOnlySpan<Vector3d?> directions = default,
        bool correct = true, FormCircularSymmetry3d? symmetry = null, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(cage);
        fit = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (surfaceLevels is < 0 or > 4 || !directions.IsEmpty && directions.Length != landed.Length ||
            creases.Length > 4 * cage.Faces.Length || !cornerSharpness.IsEmpty && cornerSharpness.Length != cage.Controls.Length ||
            !TryLandingSet(cage, landed, offset, surfaceLevels.HasValue, symmetry, out var moved))
            return false;
        var origins = new FormPullStart[landed.Length];
        for (var i = 0; i < landed.Length; i++)
        {
            Vector3d? line = directions.IsEmpty ? null : directions[i];
            if (line is { } way && Unit(way) is null)
                return false;
            origins[i] = new(landed[i].Position, line);
        }
        var target = PrepareBody(body);
        if (target.IsSheet && offset < 0)
            return false;
        var leaders = landed.ToArray();
        var edges = creases.ToArray();
        var corners = cornerSharpness.ToArray();
        var request = new LandingFit(body, target, cage, surfaceLevels, offset, symmetry, edges, corners, cancellationToken);
        return request.TryPlace(leaders, origins, moved, correct, out fit);
    }

    // Pick order identifies who reports a final point. The expanded control
    // set is used for the response budget and includes stationary partners.
    private static bool TryLandingSet(FormControlCage3d cage, ReadOnlySpan<FormControlMove> landed,
        double offset, bool countPartners, FormCircularSymmetry3d? symmetry, out HashSet<int> moved)
    {
        moved = [];
        if (landed.IsEmpty || landed.Length > cage.Controls.Length || !(Math.Abs(offset) <= 1000) ||
            countPartners && landed.Length > 256)
            return false;
        if (symmetry is not null && !FormCircularSymmetry3d.TryCreate(cage, symmetry.Point, symmetry.Direction, symmetry.Sectors,
                symmetry.Partners, out _))
            return false;

        foreach (var (id, point) in landed)
        {
            if ((uint)id >= (uint)cage.Controls.Length || !Bounded(point) || !moved.Add(id))
                return false;
            if (symmetry is not null)
                foreach (var partner in symmetry.GetOrbit(id))
                    moved.Add(partner);
        }
        return !countPartners || moved.Count <= 256;
    }

    private static bool TryPlacePartners(FormControlMove[] leaders, FormCircularSymmetry3d? symmetry,
        out FormControlMove[] moves)
    {
        moves = leaders;
        return symmetry is null || symmetry.TryConstrain(leaders, out moves);
    }

    private static ImmutableArray<FormControlMove> FinalLandings(FormControlMove[] leaders, Point3d[] positions) =>
        [.. leaders.Select(move => new FormControlMove(move.Index, positions[move.Index]))];

    // Every candidate uses a fresh copy of the same source. Only the geometry
    // of the returned cage is committed to the result.
    private sealed class LandingFit(Brep body, FormBodyPullTarget target, FormControlCage3d source,
        int? levels, double offset, FormCircularSymmetry3d? symmetry, SubdivisionCrease[] edges, double[] corners,
        CancellationToken token)
    {
        private const double Tolerance = .005;
        private int _looks = MaximumClearanceLooks;

        internal bool TryPlace(FormControlMove[] leaders, FormPullStart[] starts, HashSet<int> moved,
            bool correct, [NotNullWhen(true)] out FormPullFit? fit)
        {
            fit = null;
            if (!TryEdit(leaders, out var placed, out var indices))
                return false;
            var region = MovedFaces(placed, moved);
            var found = Verify(placed, region);
            var rounds = 0;
            var raised = 0;
            var largest = 0d;
            FormPullTrial? tried = null;
            if (correct && (found is { Answer: FormClearanceAnswer.Broken } or { Reason: FormClearanceReason.WorkLimit }) &&
                TrySearch(placed, region, indices, leaders, starts, out var search, out var higher))
            {
                rounds = search.Rounds;
                var proposed = search.Raises.Max();
                if (proposed > 0 && Crossed(starts, higher))
                    tried = new(proposed, null);
                else if (proposed > 0 && TryEdit(higher, out var candidate, out _))
                {
                    var around = MovedFaces(candidate, moved);
                    var checkedTrial = Verify(candidate, around);
                    if (checkedTrial is { Answer: not FormClearanceAnswer.Broken })
                    {
                        placed = candidate;
                        region = around;
                        found = checkedTrial;
                        foreach (var amount in search.Raises)
                            if (amount > 1e-9)
                            {
                                raised++;
                                largest = Math.Max(largest, amount);
                            }
                    }
                    else
                        tried = new(proposed, checkedTrial?.Least?.Distance);
                }
            }

            var omitted = Enumerable.Range(0, placed.Faces.Length).Except(region).ToArray();
            var rest = omitted.Length == 0 ? (FormPullClearance?)null : Verify(placed, omitted);
            var positions = placed.Controls.ToArray();
            if (levels is { } preview && !placed.TryReadFittedSurface(preview, edges, corners, out positions))
                return false;
            var final = FinalLandings(leaders, positions);
            token.ThrowIfCancellationRequested();
            fit = new(placed, final, [.. region], found, rest, rounds, raised, largest, MaximumClearanceLooks - _looks, tried);
            return true;
        }

        private bool TryEdit(FormControlMove[] leaders, [NotNullWhen(true)] out FormControlCage3d? next, out int[] indices)
        {
            token.ThrowIfCancellationRequested();
            next = null;
            indices = [];
            if (levels is null)
                foreach (var move in leaders)
                    if (!(Math.Sqrt(move.Position.OffsetFrom(default).LengthSquared) <= CoordinateLimit))
                        return false;

            if (!TryPlacePartners(leaders, symmetry, out var moves))
                return false;
            if (levels is { } preview)
            {
                // The constrained surface response uses all images in ID order.
                // The unconstrained response retains the request's pick order.
                indices = Array.ConvertAll(moves, move => move.Index);
                if (!source.TryFitSurfacePoints(moves, preview, out moves, edges, corners))
                    return false;
            }

            var controls = source.Controls.ToArray();
            foreach (var (index, position) in moves)
            {
                if (!Bounded(position))
                    return false;
                controls[index] = position;
            }
            next = new(controls, source.Faces);
            return true;
        }

        private FormPullClearance? Verify(FormControlCage3d cage, int[] faces)
        {
            try
            {
                var check = CheckClearance(body, cage, faces, offset, Tolerance, ref _looks, edges, corners, cancellationToken: token);
                token.ThrowIfCancellationRequested();
                return check;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                token.ThrowIfCancellationRequested();
                return null;
            }
        }

        private bool TrySearch(FormControlCage3d placed, int[] faces, int[] indices, FormControlMove[] leaders,
            FormPullStart[] starts,
            out FormClearanceRaises search, out FormControlMove[] higher)
        {
            search = default;
            higher = [];
            try
            {
                var ways = GetRaiseDirections(starts, offset, target.Measure);
                token.ThrowIfCancellationRequested();
                FormPullInverse? response = null;
                if (levels is { } preview)
                {
                    if (!placed.TryGetSurfaceInverse(indices, preview, out var inverse, edges, corners))
                        return false;
                    response = inverse;
                }
                var directions = new Vector3d[starts.Length];
                var landed = new Point3d[starts.Length];
                var columns = new ImmutableArray<FormControlDisplacement>[starts.Length];
                for (var i = 0; i < starts.Length; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var (point, _) = starts[i];
                    var id = leaders[i].Index;
                    var way = ways[i].GetValueOrDefault();
                    directions[i] = way;
                    landed[i] = point;
                    var unit = new Point3d(way.X, way.Y, way.Z);
                    if (symmetry is null)
                        columns[i] = [.. Lever([new(id, default)], [new(id, unit)], response)];
                    else
                    {
                        if (!symmetry.TryConstrain([new(id, default)], out var rest) ||
                            !symmetry.TryConstrain([new(id, unit)], out var moved))
                            return false;
                        columns[i] = [.. Lever(rest, moved, response)];
                    }
                }

                search = FindClearanceRaises(body, placed, faces, offset, Tolerance, columns,
                    Math.Max(5, 2 * Math.Abs(offset)), ref _looks, edges, corners, cancellationToken: token);
                token.ThrowIfCancellationRequested();
                var raised = Raise(landed, directions, search.Raises.AsSpan());
                higher = new FormControlMove[starts.Length];
                for (var i = 0; i < raised.Length; i++)
                    higher[i] = new(leaders[i].Index, raised[i]);
                return true;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                token.ThrowIfCancellationRequested();
                return false;
            }
        }

        private bool Crossed(FormPullStart[] before, FormControlMove[] after)
        {
            if (!target.IsSheet)
                return false;
            for (var i = 0; i < after.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                if (target.Crosses(before[i].Point, after[i].Position))
                    return true;
            }
            return false;
        }

        // Links::moved_faces: faces touching any corner of any incident face.
        // Select every partner even if it stayed at its original coordinates.
        private int[] MovedFaces(FormControlCage3d cage, HashSet<int> selected)
        {
            var touched = new bool[source.Controls.Length];
            foreach (var i in selected)
                touched[i] = true;
            for (var i = 0; i < touched.Length; i++)
                touched[i] |= source.Controls[i] != cage.Controls[i];
            var ring = new bool[touched.Length];
            foreach (var quad in cage.Faces)
                if (Touches(quad, touched))
                    for (var k = 0; k < 4; k++)
                        ring[quad[k]] = true;

            var faces = new List<int>();
            for (var i = 0; i < cage.Faces.Length; i++)
                if (Touches(cage.Faces[i], ring))
                    faces.Add(i);
            return faces.ToArray();

            static bool Touches(CageQuad quad, bool[] set) => set[quad.A] || set[quad.B] || set[quad.C] || set[quad.D];
        }
    }
}

public sealed partial class FormControlCage3d
{
    internal bool TryReadFittedSurface(int levels, ReadOnlySpan<SubdivisionCrease> creases,
        ReadOnlySpan<double> corners, out Point3d[] positions) =>
        TryReadSurface(_controls, levels, creases, corners, out positions);
}
