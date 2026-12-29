// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directional flux, ruled strip and corner bounds in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryEncloseProjectedVolume(out BrepVolumeEnclosure enclosure, bool signOnly, CancellationToken cancellationToken,
        VolumeProofCells? cells = null)
    {
        enclosure = default;
        if (!TryReadProjectionBounds(out var bounds, out var signs))
            return false;
        // mass/enclosure.rs::Work::over_within uses the body box. When both
        // seams meet at the only vertex, the vertex box gives no length scale.
        if (bounds.MaximumLength == 0)
            bounds = GetBounds();
        if (cells is null && TryEncloseFastProjectedVolume(bounds, signs, out enclosure, cancellationToken) &&
            (!signOnly || enclosure.Sign != BrepVolumeSign.Undecided))
            return true;

        var size = bounds.MaximumLength;
        var axisOfFlux = ReadFluxAxis(bounds);
        var target = ((Interval)Math.ScaleB(size, -10)).TightMultiply(size).TightMultiply(size);
        if (!(target.IsFinite && target.Low > 0))
            return false;

        if (signOnly && cells is null)
        {
            try
            {
                // A twist may keep every vertex in a narrow sector while
                // its walls turn almost a full revolution. Along the common
                // cap axis both caps supply exact heights. Only take this
                // direction when it proves the sign of the entire boundary.
                if (ReadTensorCapAxis() is { } capAxis &&
                    Enclose(capAxis, out var axial, alongCapAxis: true) && axial.Sign != BrepVolumeSign.Undecided)
                {
                    enclosure = axial;
                    return true;
                }
                // Moving a toroidal seam can change vertex extents without changing the material.
                // A shared analytic sweep axis can select a sharper sign certificate.
                if (ReadCommonCardinalTorusAxis(axisOfFlux) is { } torusAxis &&
                    Enclose(torusAxis, out var torusVolume) && torusVolume.Sign != BrepVolumeSign.Undecided)
                {
                    enclosure = torusVolume;
                    return true;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // The optional axis does not prevent the ordinary enclosure.
            }
        }

        var enclosed = Enclose(axisOfFlux, out enclosure);
        if (!signOnly || cells is not null || enclosed && enclosure.Sign != BrepVolumeSign.Undecided)
            return enclosed;

        // An exact-height projection may spend its entire error allowance
        // on the fixed strips of a thin wall. Resolve the strips and the
        // face sweeps together before returning an undecided volume sign.
        cells = new(1 << 17);
        return Enclose(axisOfFlux, out enclosure);

        bool Enclose(int axis, out BrepVolumeEnclosure volume, bool alongCapAxis = false) =>
            TryEncloseProjectedBoundary(VolumeProjection.Cardinal(bounds.Midpoint, axis), null, signs, 0,
                out volume, out _, cancellationToken, new VolumeFluxWork(axis, target.Low, signOnly, refineStrips: cells is not null, cells: cells), alongCapAxis);
    }

    private int? ReadTensorCapAxis()
    {
        if (_faces.Length < 3)
            return null;
        int? axis = null;
        var count = 0;
        foreach (var face in _faces)
        {
            if (face.Plane is not { } plane)
            {
                if (face is not { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                        Surface: { DegreeU: 3, DegreeV: 1 or 2, ControlPointCountU: <= 513, ControlPointCountV: <= 9 } } ||
                    !CoversAxialTensorRectangle(face))
                    return null;
                continue;
            }
            var normal = plane.AxisU.X == 0 && plane.AxisV.X == 0 ? 0 :
                plane.AxisU.Y == 0 && plane.AxisV.Y == 0 ? 1 :
                plane.AxisU.Z == 0 && plane.AxisV.Z == 0 ? 2 : -1;
            if (normal < 0 || axis is { } previous && previous != normal || ++count > 2)
                return null;
            axis = normal;
        }
        return count == 2 ? axis : null;
    }

    private int? ReadCommonCardinalTorusAxis(int ordinaryAxis)
    {
        int? axis = null;
        foreach (var face in _faces)
        {
            if (face.SurfaceLabel is not TorusFaceLabel torus)
                continue;
            var next = torus.Frame.ZAxis switch
            {
                { X: 1 or -1, Y: 0, Z: 0 } => 0,
                { X: 0, Y: 1 or -1, Z: 0 } => 1,
                { X: 0, Y: 0, Z: 1 or -1 } => 2,
                _ => -1,
            };
            if (next < 0 || next == ordinaryAxis || axis is { } previous && next != previous ||
                !(torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0 && double.IsFinite(torus.MajorRadius)) ||
                !face.NurbsForm.LiesOnAnalyticSupport(new TorusSurface3d(torus.Frame, torus.MajorRadius,
                    torus.MinorRadius, torus.TubeStartRadians)))
                return null;
            axis = next;
        }
        return axis;
    }

    private bool TryEncloseFastProjectedVolume(Bounds3d bounds, int[] signs, out BrepVolumeEnclosure enclosure,
        CancellationToken cancellationToken)
    {
        enclosure = default;
        var origin = bounds.Midpoint;
        var heights = new Interval[_faces.Length];
        for (var axis = 0; axis < 3; axis++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = 0;
            for (; face < heights.Length; face++)
                if (!TryReadProjectedHeight(_faces[face], axis, origin, out heights[face]))
                    break;
            if (face == heights.Length && TryEncloseProjectedBoundary(VolumeProjection.Cardinal(origin, axis), heights, signs,
                    maximumFaceRemainder: 0, out enclosure, out _, cancellationToken))
                return true;
        }
        // A candidate direction only selects the flux field. The actual transformed
        // nets still have to prove a small remainder in that field.
        var size = bounds.MaximumLength;
        var maximumRemainder = ((Interval)Math.ScaleB(size, -28)).TightMultiply(size).TightMultiply(size);
        return TryEncloseInSweepFrame(origin, signs, maximumRemainder.Low, out enclosure, cancellationToken);
    }

    private bool TryReadProjectionBounds(out Bounds3d bounds, out int[] signs)
    {
        bounds = Bounds3d.Empty;
        signs = [];
        if (!IsManifoldSolid || !TryReadVolumeSenses(out signs))
            return false;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        return bounds.IsBounded;
    }

    private static int ReadFluxAxis(Bounds3d bounds)
    {
        var extent = bounds.Max.OffsetFrom(bounds.Min);
        return extent.X <= extent.Y && extent.X <= extent.Z ? 0 : extent.Y <= extent.Z ? 1 : 2;
    }

    private bool TryEncloseInSweepFrame(Point3d origin, int[] signs, double maximumRemainder,
        out BrepVolumeEnclosure enclosure, CancellationToken cancellationToken)
    {
        enclosure = default;
        if (!(maximumRemainder > 0 && double.IsFinite(maximumRemainder)))
            return false;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryGetPrismPlane(face, out _, out _))
                continue;
            var surface = face.NurbsForm;
            var points = surface.ControlPoints;
            if (TryDirection(points[^surface.ControlPointCountV].OffsetFrom(points[0]), out enclosure) ||
                TryDirection(points[surface.ControlPointCountV - 1].OffsetFrom(points[0]), out enclosure))
                return true;
            // Any common sweep axis has to work for this first curved surface.
            return false;
        }

        // Mixed-contour caps can also occur on an entirely planar swept body.
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryGetPrismPlane(face, out var plane, out _) && TryDirection(plane.ZAxis, out enclosure))
                return true;
        }
        return false;

        bool TryDirection(Vector3d direction, out BrepVolumeEnclosure result)
        {
            result = default;
            return Frame3d.TryCreateFromStep(origin, direction, default, out var frame) &&
                TryEncloseProjectedBoundary(VolumeProjection.From(frame), exactHeights: null, signs, maximumRemainder,
                    out result, out _, cancellationToken);
        }
    }

    private bool TryEncloseProjectedBoundary(VolumeProjection projection, Interval[]? exactHeights, int[] signs, double maximumFaceRemainder,
        out BrepVolumeEnclosure enclosure, out VolumeFluxResult? refinement, CancellationToken cancellationToken, VolumeFluxWork? work = null,
        bool alongCapAxis = false)
    {
        enclosure = default;
        refinement = null;
        var forward = new VolumeEdgePiece[_edges.Length][];
        var backward = new VolumeEdgePiece[_edges.Length][];
        Interval flux = default, open = default, height = default, faceRemainder = default, strips = default;
        RoundedVector3d? closureBounds = null;
        var powers = work?.Powers ?? default;
        var determinant = projection.Determinant;
        if (!(determinant.IsFinite && determinant.Low > 0))
            return false;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (!TryReadMeasureBoundary(face, pairTrims: true, cancellationToken, out var loops, out var extent) ||
                !VolumeTrimLift.TryRead(face, extent, projection, cancellationToken, out var patch,
                    forVolumeSign: work?.SignOnly == true, alongCapAxis: alongCapAxis))
                return false;
            var model = new ProjectedFaceFlux();
            var integrateFace = false;
            if (exactHeights is not null)
                model = new(exactHeights[i], default);
            else if (work is null)
                model = patch.BoundProjectedFlux(cancellationToken);
            else if (TryReadProjectedHeight(face, work.Axis, projection.Origin, out var exactHeight) &&
                (!work.RefineStrips || exactHeight == default))
                model = new(exactHeight, default);
            else
                integrateFace = true;
            if (!model.Height.IsFinite || !model.RemainderDensity.IsFinite)
                return false;
            foreach (var loop in loops)
            {
                RoundedVector3d? first = null;
                RoundedVector3d previous = default;
                foreach (var (trim, uvPieces) in loop)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = trim.Edge;
                    var slots = (signs[i] > 0) != trim.IsReversed ? forward : backward;
                    ProjectedVolumeTrace? pole = null;
                    if (edge is not { } edgeId)
                    {
                        if (trim.SingularVertex is not { } vertex)
                            return false;
                        var point = Homogeneous(projection.Point(GetVertex(vertex).Point), 1);
                        if (!ProjectedVolumeTrace.TryCreate([point, point], out pole))
                            return false;
                    }
                    else if (slots[edgeId.Index] is not null)
                        return false;
                    var traces = new List<VolumeEdgePiece>[uvPieces.Length];
                    for (var k = 0; k < uvPieces.Length; k++)
                    {
                        var slot = trim.IsReversed ? uvPieces.Length - 1 - k : k;
                        var piece = uvPieces[slot];
                        var uv = piece.Controls;
                        var direction = trim.IsReversed ? -signs[i] : signs[i];
                        if (!LiftAndAddFaceFlux(piece, patch, model, direction, integrateFace, out var lifted))
                            return false;
                        traces[slot] = lifted;
                        var start = uv[0].Project();
                        var end = uv[^1].Project();
                        if (trim.IsReversed)
                            (start, end) = (end, start);
                        if (!first.HasValue)
                            first = start;
                        else if (!CloseCorner(previous, start, patch, model, signs[i], integrateFace))
                            return false;
                        if (model.Height != default)
                            foreach (var span in lifted)
                                AddFlux(span.Trace, model.Height, direction);
                        if (pole is not null)
                            foreach (var span in lifted)
                                if (!AddStrip(span.Trace, pole))
                                    return false;
                        previous = end;
                    }
                    if (edge is { } edgeWithUses)
                        slots[edgeWithUses.Index] = traces.SelectMany(pieces => pieces).ToArray();
                }
                if (first is not { } startOfLoop || !CloseCorner(previous, startOfLoop, patch, model, signs[i], integrateFace))
                    return false;
            }
        }

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (forward[i] is not { } a || backward[i] is not { } b || !CloseEdge(a, b))
                return false;
        }
        var length = (Interval)open.High;
        var capWeight = height.TightAdd(length);
        if (!powers.IsVolume && closureBounds is { } box)
        {
            // Every cone point is at most the closing length from its boundary.
            var extension = new Interval(-open.High, open.High);
            capWeight = powers.ReadPrimitive(new(box.X.TightAdd(extension), box.Y.TightAdd(extension),
                box.Z.TightAdd(extension))).Magnitude;
        }
        var caps = capWeight.TightMultiply(length).TightMultiply(length).TightDivide(4);
        var allowance = strips.TightAdd(caps);
        var uncertainty = allowance.TightAdd(faceRemainder);
        Interval localResult;
        if (work is null)
            localResult = flux.TightAdd(new(-uncertainty.High, uncertainty.High));
        else
        {
            refinement = work.Refine(flux, uncertainty.High, cancellationToken);
            if (refinement is not { } refined)
                return false;
            localResult = refined.Bounds;
            allowance = refined.Allowance;
        }
        var result = localResult.TightDivide(determinant);
        var worldGaps = allowance.TightDivide(determinant);
        if (!(result.IsFinite && worldGaps.IsFinite))
            return false;
        enclosure = new(result.Low, result.High, worldGaps.High);
        return true;

        bool CloseEdge(VolumeEdgePiece[] a, VolumeEdgePiece[] b)
        {
            if (a.Length == 1 && b.Length == 1)
            {
                return AddStrip(a[0].Trace, b[0].Trace);
            }
            // Pair the actual curve parameters after splitting both sides at the union
            // of their knot values. A single span on either side can be restricted too.
            var start = a[0].Domain.Min;
            if (start != b[0].Domain.Min || a[^1].Domain.Max != b[^1].Domain.Max)
                return false;
            var i = 0;
            var j = 0;
            while (i < a.Length && j < b.Length)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var end = Math.Min(a[i].Domain.Max, b[j].Domain.Max);
                var interval = new ParameterInterval(start, end);
                if (a[i].Trace.Restrict(a[i].Domain, interval) is not { } first ||
                    b[j].Trace.Restrict(b[j].Domain, interval) is not { } second)
                    return false;
                if (!AddStrip(first, second))
                    return false;
                if (a[i].Domain.Max == end)
                    i++;
                if (b[j].Domain.Max == end)
                    j++;
                start = end;
            }
            return i == a.Length && j == b.Length;
        }

        bool AddStrip(ProjectedVolumeTrace a, ProjectedVolumeTrace b)
        {
            if (work is not null && !work.TryTakeCells(1))
                return false;
            var bound = a.StripAllowance(b, powers);
            if (work is { RefineStrips: true })
                work.AddStrip(a, b, bound);
            else
                strips = strips.TightAdd(bound.High);
            // Any later cuts reuse these two ends. Their interior connectors
            // cancel pairwise, so they don't enlarge the corner allowance.
            open = open.TightAdd(Difference(a.Start, b.Start).Length().High).TightAdd(Difference(a.End, b.End).Length().High);
            IncludeClosure(a);
            IncludeClosure(b);
            return true;
        }

        bool AddFaceFlux(RoundedSplineControl[] uv, VolumeTrimLift patch, Interval density, int sign, bool integrateFace)
        {
            if (integrateFace)
                return patch.AddFluxSweeps(uv, sign, work!, cancellationToken);
            if (density == default)
                return true;
            if (!patch.ContainsProjectedTrim(uv))
                return false;
            faceRemainder = faceRemainder.TightAdd(density.TightMultiply(ProjectedVolumeTrace.ParameterVariation(uv)));
            return faceRemainder.High <= maximumFaceRemainder;
        }

        bool LiftAndAddFaceFlux(VolumeTrimPiece piece, VolumeTrimLift patch, ProjectedFaceFlux model,
            int sign, bool integrateFace, out List<VolumeEdgePiece> lifted)
        {
            lifted = [];
            if (!integrateFace || !patch.UsesDenseTrimPartition)
                return AddFaceFlux(piece.Controls, patch, model.RemainderDensity, sign, integrateFace) &&
                    patch.TryLiftPieces(piece, lifted, cancellationToken);
            if (!patch.TryLiftPieces(piece, lifted, cancellationToken))
                return false;
            // Use the same parameter partition for both certified operations.
            // A sweep across one knot bracket avoids accumulating the entire
            // trim span's width separately on every cell it might cross.
            foreach (var span in lifted)
            {
                var controls = RestrictVolumeBezier(piece.Controls, piece.Domain, span.Domain);
                if (!patch.AddFluxSweeps(controls, sign, work!, cancellationToken))
                    return false;
            }
            return true;
        }

        bool CloseCorner(RoundedVector3d from, RoundedVector3d to, VolumeTrimLift patch, ProjectedFaceFlux model, int sign, bool integrateFace)
        {
            if (from.IsPoint && from == to)
                return true;
            RoundedSplineControl[] uv = [new(from.X, from.Y, 0, 1), new(to.X, to.Y, 0, 1)];
            if (!LiftAndAddFaceFlux(new(new(0, 1), uv), patch, model, sign, integrateFace, out var traces))
                return false;
            foreach (var span in traces)
            {
                var trace = span.Trace;
                if (model.Height != default)
                    AddFlux(trace, model.Height, sign);
                open = open.TightAdd(trace.Speed);
                IncludeClosure(trace);
            }
            return true;
        }

        void AddFlux(ProjectedVolumeTrace trace, Interval level, int sign) =>
            flux = flux.TightAdd(trace.ProjectedArea().TightMultiply(level).TightMultiply(sign));

        void IncludeClosure(ProjectedVolumeTrace trace)
        {
            height = Math.Max(height.High, trace.Height);
            if (!powers.IsVolume)
                closureBounds = closureBounds is { } existing ? HullProjectedPoints(existing, trace.Hull) : trace.Hull;
        }
    }

    private static RoundedVector3d HullProjectedPoints(RoundedVector3d a, RoundedVector3d b) =>
        new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));

    private static bool TryReadProjectedHeight(BrepFace face, int axis, Point3d origin, out Interval height)
    {
        height = default;
        if (face.Plane is { } plane)
        {
            if (Axis(plane.AxisU, axis) == 0 && Axis(plane.AxisV, axis) == 0)
            {
                height = ((Interval)Axis(plane.Origin, axis)).TightSubtract(Axis(origin, axis));
                return true;
            }
            if (!FloatingPointExpansion.TryCross(plane.AxisU, plane.AxisV, out var cross))
                return false;
            return FloatingPointExpansion.Sign(axis == 0 ? cross.X : axis == 1 ? cross.Y : cross.Z) == 0;
        }

        var surface = face.NurbsForm;
        var points = surface.ControlPoints;
        if (ConstantCoordinate(axis))
        {
            height = ((Interval)Axis(points[0], axis)).TightSubtract(Axis(origin, axis));
            return true;
        }
        var transverseA = (axis + 1) % 3;
        var transverseB = (axis + 2) % 3;
        if (ConstantCoordinate(transverseA) || ConstantCoordinate(transverseB))
            return true;

        // Equal projected rows with equal weights make the 2D projection
        // independent of one spline axis, so its flux in this direction is zero.
        return ConstantProjectedRows(surface, transverseA, transverseB, alongU: true) ||
            ConstantProjectedRows(surface, transverseA, transverseB, alongU: false);

        bool ConstantCoordinate(int coordinate)
        {
            var controls = surface.ControlPoints;
            var first = Axis(controls[0], coordinate);
            foreach (var point in controls[1..])
                if (Axis(point, coordinate) != first)
                    return false;
            return true;
        }
    }

    private static bool ConstantProjectedRows(BSplineSurface surface, int a, int b, bool alongU)
    {
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var columns = surface.ControlPointCountV;
        for (var i = 0; i < points.Length; i++)
        {
            var first = alongU ? i % columns : i / columns * columns;
            if (Axis(points[i], a) != Axis(points[first], a) || Axis(points[i], b) != Axis(points[first], b) ||
                !weights.IsEmpty && weights[i] != weights[first])
                return false;
        }
        return true;
    }

    private static double Axis(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
    private static double Axis(Vector3d vector, int axis) => axis == 0 ? vector.X : axis == 1 ? vector.Y : vector.Z;
    private readonly record struct ProjectedFaceFlux(Interval Height, Interval RemainderDensity);
    private readonly record struct VolumeEdgePiece(ParameterInterval Domain, ProjectedVolumeTrace Trace);

    private readonly record struct VolumeProjection(Point3d Origin, RoundedVector3d X, RoundedVector3d Y, RoundedVector3d Z,
        Interval Determinant)
    {
        private static readonly RoundedVector3d WorldX = new(1, 0, 0);
        private static readonly RoundedVector3d WorldY = new(0, 1, 0);
        private static readonly RoundedVector3d WorldZ = new(0, 0, 1);

        internal static VolumeProjection Cardinal(Point3d origin, int axis) => axis switch
        {
            0 => new(origin, WorldY, WorldZ, WorldX, 1),
            1 => new(origin, WorldZ, WorldX, WorldY, 1),
            _ => new(origin, WorldX, WorldY, WorldZ, 1),
        };

        internal static VolumeProjection From(Frame3d frame)
        {
            RoundedVector3d x = new(frame.XAxis), y = new(frame.YAxis), z = new(frame.ZAxis);
            return new(frame.Origin, x, y, z, Dot(x, y.Cross(z)));
        }

        internal RoundedVector3d Point(Point3d value) => Project(Difference(new(value), new(Origin)));
        internal RoundedVector3d Direction(Vector3d value) => Project(new(value));

        private RoundedVector3d Project(RoundedVector3d value) => new(Dot(value, X), Dot(value, Y), Dot(value, Z));

        private static Interval Dot(RoundedVector3d a, RoundedVector3d b) =>
            a.X.TightMultiply(b.X).TightAdd(a.Y.TightMultiply(b.Y)).TightAdd(a.Z.TightMultiply(b.Z));
    }
}
