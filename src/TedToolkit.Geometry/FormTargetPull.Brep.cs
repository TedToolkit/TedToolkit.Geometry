// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{Target,pull}, kernel-solidcore/src/surfaces.rs
// and solidcore-ops/src/measure.rs::{closest_to_points,classify_with_normals,resolve_point_normal}.

namespace TedToolkit.Geometry;

/// <summary>How the first meeting between a Form point and a target body was resolved.</summary>
public enum FormBodyPullStatus
{
    /// <summary>No nearest point could be resolved on the requested trims.</summary>
    Unmeasured,
    /// <summary>A walk can begin at the returned station.</summary>
    Ready,
    /// <summary>The pull line has no usable direction.</summary>
    NoDirection,
    /// <summary>Neither ray met the target.</summary>
    NoCrossing,
    /// <summary>Another face hid the selected faces along the line.</summary>
    Occluded,
    /// <summary>The side of the material could not be determined.</summary>
    Unclassified,
    /// <summary>The meeting could not supply a direction for a nearest offset.</summary>
    NoNormal,
    /// <summary>The line touched the surface without establishing the required side.</summary>
    Touching,
}

/// <summary>One initial contact with a B-rep and the first station of the resulting walk, when available.</summary>
/// <param name="Status">The outcome for this point.</param>
/// <param name="Start">The initial station only when ready.</param>
/// <param name="Foot">The measured meeting point, before taking any offset.</param>
/// <param name="Face">The face hit by a line, or the face owning the selected nearest point.</param>
public readonly record struct FormBodyPullStart(FormBodyPullStatus Status, FormPullStart? Start = null,
    Point3d? Foot = null, BrepFaceId? Face = null);

public static partial class FormTargetPull
{
    /// <summary>Prepares a B-rep for nearest and line-constrained Form pulls.</summary>
    /// <param name="body">Exact solid or sheet carrying the target faces.</param>
    /// <param name="faces">Distinct faces for the initial meeting, or null for all faces.</param>
    /// <returns>A reusable target for starting, measuring and checking walks.</returns>
    /// <exception cref="ArgumentException">The target has no faces or the selection is empty, repeated or out of range.</exception>
    public static FormBodyPullTarget PrepareBody(Brep body, IEnumerable<BrepFaceId>? faces = null) => new(body, faces);
}

/// <summary>Prepared exact-body queries for a Form pull.</summary>
/// <remarks>Picked faces restrict the first meeting only. Distances, sides and intervening walls
/// during the walk belong to the entire body.</remarks>
public sealed class FormBodyPullTarget
{
    private readonly Brep _body;
    private readonly BrepFaceId[] _faces;
    private readonly bool[] _picked;
    private readonly bool?[] _outward;
    private readonly PreparedBrepRayQueries _rays;

    internal FormBodyPullTarget(Brep body, IEnumerable<BrepFaceId>? faces)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (body.Faces.IsEmpty)
            throw new ArgumentException("A pull target needs exact faces.", nameof(body));
        _body = body;
        _picked = new bool[body.Faces.Length];
        if (faces is null)
            Array.Fill(_picked, true);
        else
            foreach (var face in faces)
            {
                if ((uint)face.Index >= _picked.Length || _picked[face.Index])
                    throw new ArgumentException("Select distinct faces of the body.", nameof(faces));
                _picked[face.Index] = true;
            }
        _faces = Enumerable.Range(0, _picked.Length).Where(i => _picked[i]).Select(i => new BrepFaceId(i)).ToArray();
        if (_faces.Length == 0)
            throw new ArgumentException("Select at least one face or omit the selection.", nameof(faces));
        IsSheet = body.GetMaterialCensus().SolidCount == 0;
        for (var i = 0; !IsSheet && i < body.Edges.Length; i++)
            if (body.IsLaminaEdge(new(i)))
                IsSheet = true;
        TargetTolerance = Math.Max(body.Tolerance, 1e-9);
        _outward = body.ReadOutwardSides();
        _rays = body.PrepareRayQueries();
    }

    /// <summary>Whether this target has a free edge or no material region.</summary>
    public bool IsSheet { get; }

    /// <summary>Distance used to test membership on a sheet and to place side probes.</summary>
    public double TargetTolerance { get; }

    /// <summary>Absolute tolerance for the offset solver.</summary>
    public double LandingTolerance => Math.Max(TargetTolerance, 1e-7);

    /// <summary>Measures a batch for <see cref="FormTargetPull.Land"/> against every trimmed face.</summary>
    /// <returns>One probe per position, with null in the slot of each unresolved query.</returns>
    public FormTargetProbe?[] Measure(ReadOnlySpan<Point3d> positions)
    {
        var result = new FormTargetProbe?[positions.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var point = positions[i];
            if (!point.IsFinite)
                continue;
            try
            {
                if (Nearest(point, selectedOnly: false, default) is not { } nearest)
                    continue;
                if (!IsSheet)
                    result[i] = Classify(point, nearest.Point);
                else if (nearest.Distance > TargetTolerance)
                    result[i] = new(nearest.Point, FormTargetSide.Outside);
                else
                    result[i] = new(nearest.Point, FormTargetSide.On, NormalAt(nearest.Point));
            }
            catch (Exception error) when (Unresolved(error))
            {
                // Each failed measurement has its own slot. Cancellation still ends the walk.
                result[i] = null;
            }
        }
        return result;
    }

    /// <summary>Forms the first walk station from the closest selected trim or a two-sided line cast.</summary>
    /// <param name="point">Original Form point in model coordinates.</param>
    /// <param name="offset">Signed material offset, nonnegative on a sheet, with magnitude at most 1000 mm.</param>
    /// <param name="direction">Line direction, or null to use the nearest foot.</param>
    /// <param name="cancellationToken">Cancels between target queries.</param>
    /// <returns>A meeting and first station or the reason the point could not start.</returns>
    public FormBodyPullStart Start(Point3d point, double offset, Vector3d? direction = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(Math.Abs(offset) <= 1000) || IsSheet && offset < 0)
            throw new ArgumentOutOfRangeException(nameof(offset));
        return StartMeeting(point, offset, Meet(point, direction, cancellationToken));
    }

    // An orbit elects its leader by the kernel's contact distance before side
    // classification, even if only another member could start an offset walk.
    internal readonly record struct Meeting(FormBodyPullStatus Status, BrepFaceHit? Hit = null, Vector3d? Line = null);

    internal Meeting Meet(Point3d point, Vector3d? direction, CancellationToken cancellationToken)
    {
        if (!point.IsFinite || point.MaximumMagnitude > 100_000)
            return new(FormBodyPullStatus.Unmeasured);
        if (direction is { } line)
            return MeetLine(point, line, cancellationToken);
        try
        {
            return Nearest(point, selectedOnly: true, cancellationToken) is { } hit
                ? new(FormBodyPullStatus.Ready, hit)
                : new(FormBodyPullStatus.Unmeasured);
        }
        catch (Exception error) when (Unresolved(error))
        {
            return new(FormBodyPullStatus.Unmeasured);
        }
    }

    internal FormBodyPullStart StartMeeting(Point3d point, double offset, Meeting meeting)
    {
        if (meeting.Hit is not { } hit)
            return new(meeting.Status);
        if (meeting.Line is { } direction)
            return StartLine(point, hit, direction, offset);

        // The original point can be outside even though the short segment at the chosen
        // foot is inside a slab. Classify close to that foot using the entire body.
        FormTargetProbe probe;
        if (FormTargetPull.SideProbe(point, hit.Point, TargetTolerance) is { } sample)
        {
            if (Side(sample) is not { } side)
                return new(FormBodyPullStatus.Unclassified, null, hit.Point, hit.Face);
            probe = new(hit.Point, side);
        }
        else
            probe = new(hit.Point, FormTargetSide.On, NormalAt(hit.Point));
        return FormTargetPull.TryStartNearest(point, probe, offset, TargetTolerance, out var start)
            ? new(FormBodyPullStatus.Ready, start, hit.Point, hit.Face)
            : new(FormBodyPullStatus.NoNormal, null, hit.Point, hit.Face);
    }

    /// <summary>Tests for an intervening target face using every hit outside the endpoint neighborhoods.</summary>
    /// <remarks>For nonzero offsets use the original point on a sheet, the foot for a nearest solid walk,
    /// or the first station for a solid line walk. An unresolved ray propagates its error.</remarks>
    public bool Crosses(Point3d from, Point3d to)
    {
        var way = to.OffsetFrom(from);
        if (!way.TryGetLengthAndDirection(out _, out var direction))
            return false;
        var hits = _rays.FindFaceHits(from, direction);
        return FormTargetPull.CrossesTarget(from, to, Array.ConvertAll(hits, hit => hit.Point), TargetTolerance);
    }

    private Meeting MeetLine(Point3d point, Vector3d line, CancellationToken token)
    {
        if (FormTargetPull.LineProbes(point, line, TargetTolerance) is null ||
            !line.TryGetLengthAndDirection(out _, out var direction))
            return new(FormBodyPullStatus.NoDirection);
        BrepFaceHit? best = null;
        var occluded = false;
        // Only the first hit along each ray can qualify. Strict comparison keeps the
        // forward ray on an equal-distance tie, even when the reverse face has a lower ID.
        Consider(direction);
        Consider(direction.Scale(-1));
        if (best is not { } hit)
            return new(occluded ? FormBodyPullStatus.Occluded : FormBodyPullStatus.NoCrossing);
        return new(FormBodyPullStatus.Ready, hit, direction);

        void Consider(Vector3d ray)
        {
            token.ThrowIfCancellationRequested();
            var hits = _rays.FindFaceHits(point, ray);
            if (hits.Length == 0)
                return;
            var first = hits[0];
            if (!_picked[first.Face.Index])
                occluded = true;
            else if (!best.HasValue || first.Distance < best.Value.Distance)
                best = first;
        }
    }
    private FormBodyPullStart StartLine(Point3d point, BrepFaceHit hit, Vector3d direction, double offset)
    {
        FormPullStart? begin;
        if (offset == 0)
            begin = new(hit.Point, direction);
        else if (IsSheet)
            begin = FormTargetPull.StartOnSheetLine(point, hit.Point, direction, ReadNormal(hit.Face, hit.Point), TargetTolerance);
        else
        {
            if (FormTargetPull.LineProbes(hit.Point, direction, TargetTolerance) is not { } pair)
                return new(FormBodyPullStatus.NoDirection, null, hit.Point, hit.Face);
            if (Side(pair.Ahead) is not { } ahead || Side(pair.Behind) is not { } behind)
                return new(FormBodyPullStatus.Unclassified, null, hit.Point, hit.Face);
            begin = FormTargetPull.StartOnSolidLine(hit.Point, direction, ahead, behind, offset, TargetTolerance);
        }
        return begin.HasValue
            ? new(FormBodyPullStatus.Ready, begin, hit.Point, hit.Face)
            : new(FormBodyPullStatus.Touching, null, hit.Point, hit.Face);
    }

    // Face-scoped closest points include the trimmed edges and vertices while excluding
    // isolated wires. Iterate in record order so an equal distance never changes owner.
    private BrepFaceHit? Nearest(Point3d point, bool selectedOnly, CancellationToken token)
    {
        BrepFaceHit? best = null;
        var count = selectedOnly ? _faces.Length : _body.Faces.Length;
        for (var i = 0; i < count; i++)
        {
            token.ThrowIfCancellationRequested();
            var face = selectedOnly ? _faces[i] : new BrepFaceId(i);
            if (_body.ClosestPointOnFace(face, point, TargetTolerance) is not { } found)
                return null;
            if (best is null || found.Distance < best.Value.Distance)
                best = new(face, found.Point, found.Distance);
        }
        return best;
    }

    private FormTargetSide? Side(Point3d point) => IsSheet ? FormTargetSide.Outside : Classify(point, point)?.Side;

    private Vector3d? NormalAt(Point3d foot) => Classify(foot, foot)?.Normal;

    private FormTargetProbe? Classify(Point3d point, Point3d foot)
    {
        try
        {
            var classification = _body.ClassifyPoint(point, true, TargetTolerance, _body.Tolerance);
            if (classification.Region is { } region)
                return new(foot, _body.GetRegion(region).IsVoid ? FormTargetSide.Outside : FormTargetSide.Inside);
            if (classification.Boundary is not { } witness)
                return null;
            for (var i = 0; i < _outward.Length; i++)
                if (ReadNormal(new(i), point) is { } normal)
                    return new(foot, FormTargetSide.On, normal);
            return WitnessNormal(witness) is { } fallback ? new(foot, FormTargetSide.On, fallback) : null;
        }
        catch (Exception error) when (Unresolved(error))
        {
            return null;
        }
    }

    private Vector3d? ReadNormal(BrepFaceId face, Point3d point)
    {
        try
        {
            var tolerance = TargetTolerance + Math.Max(_body.Tolerance, _body.GetFace(face).Tolerance);
            if (_outward[face.Index] is { } reversed &&
                _body.TryGetFaceNormalAtPoint(new(face, reversed), point, tolerance, out var normal))
                return normal.Direction;
        }
        catch (Exception error) when (Unresolved(error))
        {
            // Another containing face or the classified entity can supply the normal.
        }
        return null;
    }

    private Vector3d? WitnessNormal(BrepClosestPoint hit)
    {
        if (hit.Face is { } face && _outward[face.Index] is { } reversed &&
            hit.SurfaceParameters is { } uv && _body.TryGetFaceNormalAtUv(new(face, reversed), uv, out var normal))
            return normal.Direction;
        if (hit.Edge is { } edge && hit.EdgeParameter is { } parameter)
        {
            foreach (var use in _body.GetRadialEdgeUses(edge).ToArray().OrderBy(use => use.Face.Index))
                if (_outward[use.Face.Index] is { } reverse &&
                    _body.TryGetEdgeUseFaceFrame(use, parameter, new(use.Face, reverse), out var frame))
                    return frame.Normal.Direction;
        }
        if (hit.Vertex is { } vertex)
        {
            for (var i = 0; i < _outward.Length; i++)
            {
                if (_outward[i] is not { } reverse)
                    continue;
                var side = new BrepFaceUse(new(i), reverse);
                foreach (var loop in _body.GetFace(side.Face).Loops)
                {
                    var boundary = _body.GetLoop(loop);
                    var count = boundary.Vertex.HasValue ? 1 : boundary.TrimCount;
                    for (var j = 0; j < count; j++)
                        if (_body.TryEvaluateFaceVertexUseUv(side, loop, j, out var sample) && sample.Vertex == vertex &&
                            _body.TryGetFaceNormalAtUv(side, sample.Parameters, out var atVertex))
                            return atVertex.Direction;
                }
            }
        }
        return null;
    }

    private static bool Unresolved(Exception error) => error is ArithmeticException or NotSupportedException;
}
