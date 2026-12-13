// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular convex-edge tubes and fold gate in offset/offset_executive/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryOffsetRoundedWasher(double distance, double tolerance, CancellationToken cancellationToken)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (5, 8, 5, 7) ||
            _faces.Any(face => face.SurfaceLabel is not null || face.MassAttribute.HasValue ||
                face.Plane?.DefiningPoints is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || edge.CurveLabel is not null ||
                edge.RayTraversalIsReversed || edge.IsNativeBareLine.HasValue || edge.NativeLineBasis.HasValue) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var scale = Math.Max(1, _vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var proof = Math.ScaleB(scale, -43);
        if (!(proof > 0 && proof < tolerance / 16) ||
            _faces.Any(face => face.Tolerance != 0 && Math.Abs(face.Tolerance - Tolerance) > proof) ||
            _edges.Any(edge => edge.Tolerance != 0 && Math.Abs(edge.Tolerance - Tolerance) > proof) ||
            _vertices.Any(vertex => vertex.Tolerance != 0 && Math.Abs(vertex.Tolerance - Tolerance) > proof))
            return null;

        if (ReadRoundedWasher(proof, cancellationToken) is not { } washer)
            return null;
        if (!(distance > Math.Max(tolerance, 1e-12)))
            throw new ArithmeticException("The rounded washer offset is below the modeling resolution.");

        var ridge = washer.Rings[^1];
        // The two conical normals straddle the inward radial direction. The tube
        // reaches its smallest orbit there, with radius equal to the ridge radius
        // less the offset. Use the same certified ring allowance as recognition.
        var ridgeRadius = ((RoundedInterval)ridge.Circle.Radius).TightAdd(new(-proof, proof));
        var minimumTubeRadius = ridgeRadius.TightSubtract(distance);
        if (minimumTubeRadius.Low <= tolerance)
        {
            var retry = ((RoundedInterval)ridgeRadius.Low).TightSubtract(2 * tolerance).Low;
            double? provedRegularRetry = retry > Math.Max(tolerance, 1e-12) && retry < distance ? retry : null;
            throw new BrepOffsetTubeFoldException(ridge.Edge, distance, minimumTubeRadius.High <= 0, provedRegularRetry);
        }

        var axis = washer.Frame.ZAxis;
        var origin = washer.Frame.Origin;
        var meridian = Array.ConvertAll(washer.Rings, ring =>
            new Point3d(ring.Circle.Radius, 0, ring.Circle.Center.OffsetFrom(origin).Dot(axis)));
        var result = BrepPrimitives.BuildRoundedWasherMeridian(meridian, distance, tolerance, cancellationToken)
            .WithTolerance(tolerance).Transform(Transform3d.FromFrame(washer.Frame), preserveTolerances: true);
        if ((result._faces.Length, result._edges.Length, result._vertices.Length) != (10, 18, 10) ||
            result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new InvalidOperationException("The displaced washer and its rim tubes did not produce one outward solid.");
        return result;
    }

    private (GrooveRing[] Rings, Frame3d Frame)? ReadRoundedWasher(double proof, CancellationToken cancellationToken)
    {
        try
        {
            var rings = ReadGrooveRings(proof, cancellationToken);
            if (rings.Length != 5 || GetMaterialCensus() != (1, 0))
                return null;
            var ridge = rings.MinBy(ring => ring.Circle.Radius)!;
            var origin = ridge.Circle.Center;
            var axis = ridge.Circle.Frame.ZAxis;
            if (!Frame3d.TryCreateFromStep(origin, axis, ridge.Circle.Frame.XAxis, out var frame) ||
                rings.Any(ring => ring.Circle.Frame.ZAxis.Cross(axis).Length * ring.Circle.Radius > proof ||
                    ring.Circle.Center.OffsetFrom(origin).Cross(axis).Length > proof))
                return null;

            if (rings.Where(ring => Station(ring) < -proof).OrderBy(ring => ring.Circle.Radius).ToArray()
                    is not [var lowMouth, var lowOuter] ||
                rings.Where(ring => Station(ring) > proof).OrderBy(ring => ring.Circle.Radius).ToArray()
                    is not [var highMouth, var highOuter])
                return null;

            var halfHeight = Station(highMouth);
            if (ridge.Circle.Radius <= proof || lowMouth.Circle.Radius - ridge.Circle.Radius <= proof ||
                lowOuter.Circle.Radius - lowMouth.Circle.Radius <= proof ||
                Math.Abs(Station(lowMouth) + halfHeight) > proof ||
                Math.Abs(Station(lowOuter) - Station(lowMouth)) > proof ||
                Math.Abs(Station(highOuter) - halfHeight) > proof ||
                Math.Abs(highOuter.Circle.Radius - lowOuter.Circle.Radius) > proof ||
                Math.Abs(highMouth.Circle.Radius - lowMouth.Circle.Radius) > proof ||
                Math.Abs(lowMouth.Circle.Radius - ridge.Circle.Radius - halfHeight) > proof)
                return null;

            GrooveRing[] ordered = [lowMouth, lowOuter, highOuter, highMouth, ridge];
            if (SharedFace(lowMouth, lowOuter) is not { } bottom || SharedFace(highOuter, highMouth) is not { } top ||
                SharedFace(lowOuter, highOuter) is not { } outer || SharedFace(highMouth, ridge) is not { } upperSlope ||
                SharedFace(ridge, lowMouth) is not { } lowerSlope ||
                new HashSet<BrepFaceId> { bottom, top, outer, upperSlope, lowerSlope }.Count != 5 ||
                !IsGroovePlane(bottom, lowOuter, lowMouth, axis, proof) || !IsGroovePlane(top, highOuter, highMouth, axis, proof) ||
                !IsBand(outer, lowOuter, highOuter, conical: false) ||
                !IsBand(upperSlope, ridge, highMouth, conical: true) ||
                !IsBand(lowerSlope, lowMouth, ridge, conical: true))
                return null;

            for (var index = 0; index < _edges.Length; index++)
                if (!TryBoundEdgeTrimGap(new(index), proof, out _, cancellationToken, usePiecewiseSplineProof: true))
                    return null;
            return CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? (ordered, frame) : null;

            double Station(GrooveRing ring) => ring.Circle.Center.OffsetFrom(origin).Dot(axis);

            bool IsBand(BrepFaceId id, GrooveRing first, GrooveRing last, bool conical)
            {
                if (ReadPeriodicBand(GetFace(id), first.Edge) is not { } band ||
                    !HasGrooveRadialSense(id, band, origin, axis, inward: conical))
                    return false;
                return band.Bottom.Edge == first.Edge
                    ? IsGrooveBand(band, first, last, axis, proof, conical)
                    : IsGrooveBand(band, last, first, axis.Scale(-1), proof, conical);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        static BrepFaceId? SharedFace(GrooveRing a, GrooveRing b)
        {
            var first = b.HasFace(a.First);
            var second = b.HasFace(a.Second);
            return first == second ? null : first ? a.First : a.Second;
        }
    }
}

public static partial class BrepPrimitives
{
    internal static Brep BuildRoundedWasherMeridian(Point3d[] corners, double distance, double tolerance,
        CancellationToken cancellationToken)
    {
        var normals = new Vector3d[corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var direction = corners[(i + 1) % corners.Length].OffsetFrom(corners[i]);
            if (!new Vector3d(direction.Z, 0, -direction.X).TryNormalizeDirection(out normals[i]))
                throw new ArithmeticException("The rounded washer has a collapsed meridian leg.");
        }

        var profile = new BSplineCurve[2 * corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = (i + 1) % corners.Length;
            var corner = corners[next];
            var first = normals[i];
            var last = normals[next];
            profile[2 * i] = new LineSegment3d(corners[i].Along(first, distance),
                corner.Along(first, distance)).ToBSplineCurve();

            var start = Math.Atan2(first.Z, first.X);
            var end = Math.Atan2(last.Z, last.X);
            if (end <= start)
                end += Math.Tau;
            profile[2 * i + 1] = BoreMeridianArc(corner, distance, start, end);
        }
        return CreateRotationalSweep(profile, default, new(0, 0, 1), 360, tolerance: tolerance);
    }
}
