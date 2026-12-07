// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the measured line, arc and helix path in sweep/stations.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An analytic line, circular arc or helix in a path used to place sweep sections.</summary>
public readonly record struct SweepStationPiece
{
    /// <summary>Creates a directed line piece.</summary>
    public SweepStationPiece(LineSegment3d line) => Segment = new(line);

    /// <summary>Creates a screw piece. Zero rise describes a circular arc.</summary>
    /// <param name="rotation">The starting position, axis point, unit axis and positive angle in radians.</param>
    /// <param name="risePerRadian">The signed axial advance per radian.</param>
    public SweepStationPiece(SweepPathRotation rotation, double risePerRadian = 0)
    {
        Segment = new(rotation);
        RisePerRadian = risePerRadian;
    }

    /// <summary>Gets the line or circular part of the path piece.</summary>
    public SweepPathSegment Segment { get; }

    /// <summary>Gets the signed axial advance per radian.</summary>
    public double RisePerRadian { get; }
}

/// <summary>Requests a path station by arc-length fraction or by its corner index.</summary>
public readonly record struct SweepStationRequest
{
    private SweepStationRequest(double fraction, int? cornerIndex) => (Fraction, CornerIndex) = (fraction, cornerIndex);

    /// <summary>Gets the arc-length fraction for an ordinary station.</summary>
    public double Fraction { get; }

    /// <summary>Gets the zero-based corner index when a mitre is requested.</summary>
    public int? CornerIndex { get; }

    /// <summary>Requests an ordinary station at a fraction from zero through one.</summary>
    public static SweepStationRequest At(double fraction) => new(fraction, null);

    /// <summary>Requests the mitre at a corner, counted only at joints with a tangent break.</summary>
    public static SweepStationRequest AtCorner(int index) => new(0, index);
}

/// <summary>A placed section's fraction, origin and linear map from the authored section.</summary>
/// <param name="Fraction">The fraction of the path's arc length.</param>
/// <param name="Origin">The image of the path's start, which can be off the path when guides translate it.</param>
/// <param name="LinearMap">The orientation, scale and possible mitre stretch, with zero translation.</param>
public readonly record struct SweepStation(double Fraction, Point3d Origin, Transform3d LinearMap)
{
    /// <summary>Creates the affine map that places authored world coordinates at this station.</summary>
    /// <param name="pathStart">The measured path's start in the authored world coordinates.</param>
    public Transform3d GetPlacement(Point3d pathStart) =>
        LinearMap.WithOrigin(Origin.Along(LinearMap.Transform(pathStart.OffsetFrom(default)), -1));
}

/// <summary>A measured analytic path that can place sections by arc length and by corner.</summary>
public sealed partial class SweepStationPath
{
    private const double JoinedTangentsTolerance = 1e-8;
    private const double EndpointTolerance = 1e-9;
    private readonly MeasuredPiece[] _pieces;
    private readonly int[] _corners;

    /// <summary>Measures an ordered chain of one to 1,000 directed pieces.</summary>
    /// <param name="pieces">The analytic path pieces, in traversal order.</param>
    /// <exception cref="ArgumentException">A piece is invalid, adjacent endpoints do not meet, or the path doubles back.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The piece count is invalid.</exception>
    /// <exception cref="ArithmeticException">The cumulative arc length cannot be represented.</exception>
    public SweepStationPath(ReadOnlySpan<SweepStationPiece> pieces)
    {
        if (pieces.Length is < 1 or > 1000)
            throw new ArgumentOutOfRangeException(nameof(pieces));
        _pieces = new MeasuredPiece[pieces.Length];
        var corners = new List<int>();
        var cumulative = 0d;
        var carried = Transform3d.Identity;
        var previous = default(PathSample);
        for (var i = 0; i < pieces.Length; i++)
        {
            var geometry = ReadGeometry(pieces[i]);
            var first = geometry.At(0);
            var last = geometry.At(1);
            var join = default(PathCorner);
            var before = carried;
            if (i > 0)
            {
                if (!Coincide(previous.Point, first.Point))
                    throw new ArgumentException("The path's pieces must meet end to start.", nameof(pieces));
                join = ReadCorner(previous.Tangent, first.Tangent);
                if (join.StretchFactor > 0)
                    corners.Add(i);
                carried = carried.Then(join.Turn);
            }
            _pieces[i] = new(geometry, cumulative, before, carried, join);
            var next = cumulative + geometry.Length;
            if (!(next > cumulative && double.IsFinite(next)))
                throw new ArithmeticException("The path's cumulative length cannot be represented.");
            cumulative = next;
            carried = carried.Then(last.Rotation);
            previous = last;
        }
        Length = cumulative;
        Start = _pieces[0].Geometry.At(0).Point;
        End = previous.Point;
        JointFractions = [.. _pieces.Skip(1).Select(piece => piece.StartLength / Length)];
        _corners = [.. corners];
        CornerFractions = [.. _corners.Select(i => JointFractions[i - 1])];
    }

    /// <summary>Gets the measured arc length of the path.</summary>
    public double Length { get; }

    /// <summary>Gets the start of the first piece.</summary>
    public Point3d Start { get; }

    internal Vector3d StartTangent => _pieces[0].Geometry.At(0).Tangent;

    internal bool HasTangentClosure =>
        StartTangent.Subtract(_pieces[^1].Geometry.At(1).Tangent).Length <= JoinedTangentsTolerance;

    internal (SweepPathRotation? Rotation, double Rise) ReadSweepPiece(int index)
    {
        var piece = _pieces[index].Geometry;
        return piece.Angle == 0 ? (null, 0) :
            (new SweepPathRotation(piece.Origin.Along(piece.Offset, 1), piece.Origin, piece.Direction, piece.Angle), piece.Rise);
    }

    /// <summary>Gets the end of the last piece.</summary>
    public Point3d End { get; }

    /// <summary>Gets whether the path ends within the path join tolerance of its start.</summary>
    public bool IsClosed => Coincide(Start, End);

    /// <summary>Gets the arc-length fractions of all internal joins, including smooth joins.</summary>
    public ImmutableArray<double> JointFractions { get; }

    /// <summary>Gets the arc-length fractions of the joins with a tangent break, in path order.</summary>
    public ImmutableArray<double> CornerFractions { get; }

    private static bool Coincide(Point3d first, Point3d second) =>
        first.OffsetFrom(second).Length <= EndpointTolerance * (1 + first.OffsetFrom(default).Length);

    private readonly record struct PathSample(Point3d Point, Vector3d Tangent, Transform3d Rotation);

    private readonly record struct PathCorner(Transform3d Turn, Transform3d HalfTurn,
        Vector3d Bisector, Vector3d Stretch, double StretchFactor);

    private readonly record struct MeasuredPiece(PieceGeometry Geometry, double StartLength, Transform3d BeforeCorner,
        Transform3d StartRotation, PathCorner Corner);

    private readonly record struct PieceGeometry(Point3d Origin, Vector3d Direction, Vector3d Offset,
        double Angle, double Rise, double Length)
    {
        internal double TangentTurn => Angle == 0 ? 0 : Angle * Offset.Length / double.Hypot(Offset.Length, Rise);

        internal PathSample At(double fraction)
        {
            if (Angle == 0)
                return new(Origin.Along(Offset, fraction), Direction, default);
            var phi = Angle * fraction;
            var screw = Transform3d.Identity.Rotate(Direction, phi);
            var radial = screw.Transform(Offset);
            var point = Origin.Along(radial, 1).Along(Direction, Rise * phi);
            var tangent = Unit(Direction.Cross(radial).Add(Direction.Scale(Rise)), "The path piece has no tangent.");
            // Remove the helix's integrated torsion from the rotation about the screw axis.
            var rotation = Rise == 0 ? screw : screw.Rotate(tangent, -Rise * phi / double.Hypot(Offset.Length, Rise));
            if (!point.IsFinite)
                throw new ArithmeticException("The path point exceeds double precision.");
            return new(point, tangent, rotation);
        }
    }

    private static PieceGeometry ReadGeometry(SweepStationPiece piece)
    {
        if (piece.Segment.Line is { } line)
        {
            var step = line.End.OffsetFrom(line.Start);
            var length = step.Length;
            if (!line.Start.IsFinite || !line.End.IsFinite ||
                !(length > EndpointTolerance * (1 + line.Start.OffsetFrom(default).Length)) || !double.IsFinite(length))
                throw new ArgumentException("A line piece needs finite endpoints and positive length.", nameof(piece));
            return new(line.Start, step.Divide(length), step, 0, 0, length);
        }
        if (piece.Segment.Rotation is not { } arc || !arc.TryReadGeometry(out var axis, out var offset, out var radius) ||
            Math.Abs(arc.Axis.Length - 1) > 1e-12 || !(arc.AngleRadians > 0 && arc.AngleRadians / Math.Tau <= 1000) ||
            !(radius > 0) || !double.IsFinite(piece.RisePerRadian))
            throw new ArgumentException("A screw piece needs a unit axis, positive radius and at most 1,000 turns.", nameof(piece));
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        var foot = arc.Start.Along(radial, -1);
        return new(foot, axis, radial, arc.AngleRadians, piece.RisePerRadian,
            arc.AngleRadians * double.Hypot(radius, piece.RisePerRadian));
    }

    private static PathCorner ReadCorner(Vector3d arriving, Vector3d leaving)
    {
        var change = leaving.Subtract(arriving);
        if (change.Length <= JoinedTangentsTolerance)
            return default;
        var cross = arriving.Cross(leaving);
        var axis = Unit(cross, "The path doubles back at a corner.");
        var angle = Math.Atan2(cross.Length, arriving.Dot(leaving));
        return new(Transform3d.Identity.Rotate(axis, angle), Transform3d.Identity.Rotate(axis, angle * .5),
            Unit(arriving.Add(leaving), "The corner has no bisector."), Unit(change, "The corner has no mitre direction."),
            1 / Math.Cos(angle * .5));
    }

    private (double Fraction, PathSample Sample, PathCorner Corner) Locate(SweepStationRequest request)
    {
        if (request.CornerIndex is { } corner)
        {
            if ((uint)corner >= _corners.Length)
                throw new ArgumentOutOfRangeException(nameof(request), "The path does not have this corner.");
            var piece = _pieces[_corners[corner]];
            return (CornerFractions[corner], new(piece.Geometry.At(0).Point, piece.Corner.Bisector,
                piece.BeforeCorner.Then(piece.Corner.HalfTurn)), piece.Corner);
        }
        var fraction = request.Fraction;
        if (!(fraction >= 0 && fraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(request), "A station fraction must be between zero and one.");
        var index = JointFractions.AsSpan().BinarySearch(fraction);
        var active = _pieces[index >= 0 ? index + 1 : ~index];
        var local = index >= 0 ? 0 : fraction == 1 ? 1 :
            Math.Clamp((fraction * Length - active.StartLength) / active.Geometry.Length, 0, 1);
        var sample = active.Geometry.At(local);
        return (fraction, sample with { Rotation = active.StartRotation.Then(sample.Rotation) }, default);
    }

    private static Vector3d Unit(Vector3d vector, string message) =>
        vector.TryUnitize(out var unit) ? unit : throw new ArgumentException(message);
}
