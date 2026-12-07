// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Piece in solidcore/src/teeth/outline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The location of a piece on a tooth outline.</summary>
public enum ToothOutlineRole
{
    /// <summary>The working tooth side.</summary>
    Flank,
    /// <summary>A round that joins the flank to the root.</summary>
    Fillet,
    /// <summary>The top of a tooth.</summary>
    Tip,
    /// <summary>The bottom of the space between teeth.</summary>
    Root,
}

/// <summary>A directed piece of a planar tooth outline.</summary>
public abstract record ToothOutlinePiece
{
    private ToothOutlinePiece() { }

    /// <summary>The piece's location on the tooth.</summary>
    public abstract ToothOutlineRole Role { get; }

    /// <summary>The directed start point.</summary>
    public abstract Point2d Start { get; }

    /// <summary>The directed end point.</summary>
    public abstract Point2d End { get; }

    /// <summary>Returns the same geometry with its direction reversed.</summary>
    public ToothOutlinePiece Reverse() => this switch
    {
        Arc arc => arc with { StartAngle = arc.StartAngle + arc.Sweep, Sweep = -arc.Sweep },
        Line line => line with { From = line.To, To = line.From },
        Polyline line => line with { Points = line.Points.IsDefault ? [] : [.. line.Points.Reverse()] },
        Spline spline => spline with { Curve = spline.Curve.Reverse() },
        _ => throw new InvalidOperationException("The tooth piece kind is not supported."),
    };

    /// <summary>Returns the piece rotated by an angle in radians about the tooth axis.</summary>
    public ToothOutlinePiece Rotate(double angle)
    {
        var (sine, cosine) = Math.SinCos(angle);
        return this switch
        {
            Arc arc => arc with { Center = Move(arc.Center), StartAngle = arc.StartAngle + angle },
            Line line => line with { From = Move(line.From), To = Move(line.To) },
            Polyline line => line with { Points = line.Points.IsDefault ? [] : [.. line.Points.Select(Move)] },
            Spline spline => spline with { Curve = spline.Curve.Rotate(sine, cosine) },
            _ => throw new InvalidOperationException("The tooth piece kind is not supported."),
        };

        Point2d Move(Point2d point) => ToothOutline.Rotate(point, sine, cosine);
    }

    /// <summary>An exact circular arc with angles measured in radians.</summary>
    public sealed record Arc(Point2d Center, double Radius, double StartAngle, double Sweep, ToothOutlineRole Kind) : ToothOutlinePiece
    {
        /// <inheritdoc />
        public override ToothOutlineRole Role => Kind;
        /// <inheritdoc />
        public override Point2d Start => ToothCurveSampling.PointOnCircle(Center, Radius, StartAngle);
        /// <inheritdoc />
        public override Point2d End => ToothCurveSampling.PointOnCircle(Center, Radius, StartAngle + Sweep);
    }

    /// <summary>An exact straight piece.</summary>
    public sealed record Line(Point2d From, Point2d To, ToothOutlineRole Kind) : ToothOutlinePiece
    {
        /// <inheritdoc />
        public override ToothOutlineRole Role => Kind;
        /// <inheritdoc />
        public override Point2d Start => From;
        /// <inheritdoc />
        public override Point2d End => To;
    }

    /// <summary>A curve supplied as ordered points, with both ends included.</summary>
    /// <remarks>For a curved source, the caller supplies points already within the outline's curve tolerance.</remarks>
    public sealed record Polyline(ImmutableArray<Point2d> Points, ToothOutlineRole Kind) : ToothOutlinePiece
    {
        /// <inheritdoc />
        public override ToothOutlineRole Role => Kind;
        /// <summary>The directed start point.</summary>
        /// <exception cref="ToothOutlineException">The piece contains no points.</exception>
        public override Point2d Start => Points.IsDefaultOrEmpty ? throw new ToothOutlineException(ToothOutlineRefusal.OpenJoin) : Points[0];
        /// <summary>The directed end point.</summary>
        /// <exception cref="ToothOutlineException">The piece contains no points.</exception>
        public override Point2d End => Points.IsDefaultOrEmpty ? throw new ToothOutlineException(ToothOutlineRefusal.OpenJoin) : Points[^1];
    }

    /// <summary>A continuous polynomial spline with a proof of each chord's approximation error.</summary>
    public sealed record Spline(ToothSplineCurve Curve, ToothOutlineRole Kind) : ToothOutlinePiece
    {
        /// <inheritdoc />
        public override ToothOutlineRole Role => Kind;
        /// <inheritdoc />
        public override Point2d Start => Curve.Evaluate(Curve.Domain.Min);
        /// <inheritdoc />
        public override Point2d End => Curve.Evaluate(Curve.Domain.Max);
    }
}
