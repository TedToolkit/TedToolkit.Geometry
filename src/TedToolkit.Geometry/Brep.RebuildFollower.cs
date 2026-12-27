// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/edit.rs::edge_orders, seam_orders and edit_faces.

namespace TedToolkit.Geometry;

/// <summary>Limits used to grade shared edges and closed face seams before and after a refit.</summary>
/// <param name="Gap">Maximum distance between the two projected feet in model units.</param>
/// <param name="NormalAngleRadians">Maximum angle between the oriented normals, in radians.</param>
/// <param name="CurvatureJump">Maximum jump in section curvature, in inverse model units.</param>
public readonly record struct BrepRefitContinuityLimits(double Gap, double NormalAngleRadians, double CurvatureJump);

/// <summary>The first sampled seam whose consecutive continuity order declined.</summary>
/// <param name="Edge">The unchanged edge ID in the source body.</param>
/// <param name="Before">Original order, from zero through two.</param>
/// <param name="After">New order, or null when the gap exceeds the positional limit.</param>
/// <param name="AngleBeforeDegrees">Largest measured normal angle before the edit in degrees.</param>
/// <param name="AngleAfterDegrees">Largest measured normal angle after the edit in degrees.</param>
public sealed record BrepRefitContinuityLoss(BrepEdgeId Edge, int Before, int? After,
    double AngleBeforeDegrees, double AngleAfterDegrees);

/// <summary>The spline degrees and control counts in each chart direction.</summary>
public readonly record struct BrepRefitNetShape(int DegreeU, int DegreeV, int CountU, int CountV);

/// <summary>One requested face, its old and fitted nets, and its certified deviation in model units.</summary>
public readonly record struct BrepRefitFaceChange(BrepFaceId Face, BrepRefitNetShape Before,
    BrepRefitNetShape After, double DeviationBound);

/// <summary>How the edit constrains a boundary of a requested face.</summary>
public enum BrepRefitEdgeKind
{
    /// <summary>A single use follows its fitted face.</summary>
    Free,
    /// <summary>Two sides of one chart share the fitted row.</summary>
    Seam,
    /// <summary>Two selected faces share the fitted row.</summary>
    Inner,
    /// <summary>An unselected neighbor receives a new trim on its original support.</summary>
    Followed,
    /// <summary>The original boundary is retained exactly.</summary>
    Held,
}

/// <summary>An edited boundary, its movement bound and the largest measured normal angle.</summary>
/// <param name="Edge">Original edge ID.</param>
/// <param name="Kind">Constraint applied to the edge.</param>
/// <param name="MaximumMovement">Largest incident selected face bound, zero for a held row.
/// The original spatial edge tolerance adds to this bound for the stored curve.</param>
/// <param name="AngleAfterDegrees">Largest angle in degrees, or null for an open edge or no usable station.</param>
public readonly record struct BrepRefitEdgeChange(BrepEdgeId Edge, BrepRefitEdgeKind Kind,
    double MaximumMovement, double? AngleAfterDegrees);

/// <summary>Accepted faces in request order and their unique edges in ascending ID order.</summary>
public sealed record BrepRefitReport(IReadOnlyList<BrepRefitFaceChange> Faces, IReadOnlyList<BrepRefitEdgeChange> Edges);

public sealed partial class Brep
{
    /// <summary>Refits rectangular spline faces while preserving the measured continuity of their seams through G2.</summary>
    /// <param name="requests">One target space per selected face.</param>
    /// <param name="maximumDeviation">Finite positive upper limit on each certified face deviation.</param>
    /// <param name="keep">Finite nonnegative limits for both the original and the proposed seams.</param>
    /// <param name="cancellationToken">Cancels fitting, assembly and continuity checks.</param>
    /// <returns>The edited body and certified bounds in request order. A deviation miss returns a null body
    /// and null loss. A continuity loss returns a null body and identifies the first affected edge.</returns>
    /// <remarks>The same selection, fit and certificate budgets as <see cref="RefitSplineFaces"/> apply.
    /// The guard requests 33 stations including the ends and omits unresolved stations. It compares edges
    /// between distinct faces in edge order before checking each face's own seams. Free boundaries and
    /// seams without an original measured order impose no constraint.</remarks>
    /// <exception cref="ArgumentException">A request, tolerance or work budget is invalid.</exception>
    /// <exception cref="NotSupportedException">A required refit or continuity measurement is unsupported.</exception>
    /// <exception cref="ArithmeticException">A fit, boundary or geometry check failed.</exception>
    /// <exception cref="InvalidOperationException">The refit lost a required topology or solid certificate.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public (Brep? Body, double[] DeviationBounds, BrepRefitContinuityLoss? Loss) RefitSplineFacesWithContinuity(
        ReadOnlySpan<BrepFaceRefitPlan> requests, double maximumDeviation, BrepRefitContinuityLimits keep,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var result = RefitSplineFacesWithReport(requests, maximumDeviation, keep, cancellationToken);
        return (result.Body, result.DeviationBounds, result.Loss);
    }

    /// <summary>Refits spline faces and reports each fitted net and boundary, including angles on shared edges.</summary>
    /// <param name="requests">Distinct faces with their requested degrees and span counts.</param>
    /// <param name="maximumDeviation">Positive finite deviation limit in model units.</param>
    /// <param name="keep">Optional limits for preserving the initial measured order through G2.
    /// Omit to report the final angles with positional closure alone.</param>
    /// <param name="cancellationToken">Cancels the fit or measurements.</param>
    /// <returns>An accepted body with its report. A tolerance miss or continuity loss returns
    /// null for both, with the proposed bounds and any measured loss.</returns>
    /// <remarks>The fitting and topology requirements of <see cref="RefitSplineFaces"/> apply.
    /// Angle measurements request 33 stations including the endpoints.</remarks>
    public (Brep? Body, double[] DeviationBounds, BrepRefitContinuityLoss? Loss, BrepRefitReport? Report)
        RefitSplineFacesWithReport(ReadOnlySpan<BrepFaceRefitPlan> requests, double maximumDeviation,
            BrepRefitContinuityLimits? keep = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (keep is { } limits && (!Valid(limits.Gap) || !Valid(limits.NormalAngleRadians) || !Valid(limits.CurvatureJump)))
            throw new ArgumentOutOfRangeException(nameof(keep), "Continuity limits must be finite and nonnegative.");

        // Fit once. Holding, following, the deviation certificate and the solid check precede a continuity loss.
        var (candidate, bounds) = RefitSplineFacesCore(requests, maximumDeviation, cancellationToken, out var held);
        if (candidate is null)
            return (null, bounds, null, null);

        const int stationsPerEdge = 33;
        var shared = new SortedSet<int>();
        var seams = new SortedDictionary<int, (BrepFaceId Face, bool FixedU)>();
        var faces = new BrepRefitFaceChange[requests.Length];
        var movement = new SortedDictionary<int, double>();
        var picked = new HashSet<BrepFaceId>();
        for (var i = 0; i < requests.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var request = requests[i];
            picked.Add(request.Face);
            var original = GetFace(request.Face);
            faces[i] = new(request.Face, Shape(original.NurbsForm), Shape(candidate.GetFace(request.Face).NurbsForm), bounds[i]);
            foreach (var side in ReadSplineFaceSides(original, allowSplit: true))
            {
                var edge = side.Trim.Edge!.Value;
                movement[edge.Index] = Math.Max(movement.GetValueOrDefault(edge.Index), bounds[i]);
                if (GetRadialEdgeUses(edge) is not [var a, var b])
                    continue;
                if (a.Face != b.Face)
                    shared.Add(edge.Index);
                else
                    seams[edge.Index] = (request.Face, side.FixedU);
            }
        }

        var angles = new Dictionary<int, double>();
        foreach (var index in shared)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(index);
            var before = keep.HasValue ? ReadShared(this, edge) : [];
            if (Compare(edge, before, ReadShared(candidate, edge)) is { } loss)
                return (null, bounds, loss, null);
        }
        foreach (var (index, seam) in seams)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(index);
            var before = keep.HasValue ? ReadClosed(GetFace(seam.Face).NurbsForm, seam.FixedU) : [];
            if (Compare(edge, before, ReadClosed(candidate.GetFace(seam.Face).NurbsForm, seam.FixedU)) is { } loss)
                return (null, bounds, loss, null);
        }
        cancellationToken.ThrowIfCancellationRequested();
        var edges = new List<BrepRefitEdgeChange>(movement.Count);
        foreach (var (index, bound) in movement)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(index);
            var kind = held.Contains(edge) ? BrepRefitEdgeKind.Held :
                seams.ContainsKey(index) ? BrepRefitEdgeKind.Seam :
                !shared.Contains(index) ? BrepRefitEdgeKind.Free :
                GetRadialEdgeUses(edge) is [var a, var b] && picked.Contains(a.Face) && picked.Contains(b.Face)
                    ? BrepRefitEdgeKind.Inner : BrepRefitEdgeKind.Followed;
            edges.Add(new(edge, kind, kind == BrepRefitEdgeKind.Held ? 0 : bound,
                angles.TryGetValue(index, out var degrees) ? degrees : null));
        }
        return (candidate, bounds, null, new(Array.AsReadOnly(faces), edges.AsReadOnly()));

        static BrepRefitNetShape Shape(BSplineSurface s) => new(s.DegreeU, s.DegreeV, s.ControlPointCountU, s.ControlPointCountV);

        static bool Valid(double value) => double.IsFinite(value) && value >= 0;

        static SeamContinuityStation[] ReadShared(Brep body, BrepEdgeId edge)
        {
            var pair = body.GetOutwardSeamFaceUses(edge) ?? throw new NotSupportedException($"Cannot orient edge {edge.Index}.");
            return body.SampleEdgeContinuity(edge, pair.First, pair.Second, stationsPerEdge);
        }

        // Project against two unrelated supports. Projecting onto the same closed surface twice
        // can put both feet on the same lip and hide a kink.
        static SeamContinuityStation[] ReadClosed(BSplineSurface surface, bool fixedU)
        {
            var (a, b) = fixedU ? surface.DomainU : surface.DomainV;
            var middle = a + (b - a) * .5;
            var (low, high) = fixedU ? surface.SplitU(middle) : surface.SplitV(middle);
            var guide = fixedU ? low.CreateIsoCurveAtU(a) : low.CreateIsoCurveAtV(a);
            var (c, d) = fixedU ? surface.DomainV : surface.DomainU;
            return SeamContinuityQueries.Sample(guide, new(c, d),
                (new BrepFace(low, []), false), (new BrepFace(high, []), false), stationsPerEdge);
        }

        BrepRefitContinuityLoss? Compare(BrepEdgeId edge, SeamContinuityStation[] original, SeamContinuityStation[] fitted)
        {
            if (fitted.Length > 0)
                angles.Add(edge.Index, double.RadiansToDegrees(fitted.Max(station => station.Measure.NormalAngleRadians)));
            if (original.Length == 0)
                return null;
            var (order, angleBefore) = Grade(original);
            if (order is not { } before)
                return null;
            if (fitted.Length == 0)
                throw new NotSupportedException($"Continuity at edge {edge.Index} can no longer be measured.");
            var (after, angleAfter) = Grade(fitted);
            if (after >= before)
                return null;
            return new(edge, before, after, angleBefore, angleAfter);
        }

        (int? Order, double AngleDegrees) Grade(SeamContinuityStation[] stations)
        {
            var gap = 0d;
            var angle = 0d;
            var jump = 0d;
            foreach (var station in stations)
            {
                gap = Math.Max(gap, station.Measure.Gap);
                angle = Math.Max(angle, station.Measure.NormalAngleRadians);
                jump = Math.Max(jump, station.Measure.CurvatureJump);
            }
            int? order = null;
            if (keep is { } guard && gap <= guard.Gap)
                order = angle <= guard.NormalAngleRadians ? jump <= guard.CurvatureJump ? 2 : 1 : 0;
            return (order, double.RadiansToDegrees(angle));
        }
    }
}
