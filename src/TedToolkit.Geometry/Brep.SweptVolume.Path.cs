// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/swept_volume.rs::{PathPiece, swept_volume_along}
// and solidcore-sweep/src/sweep/swept_volume.rs::{slides_round_as_turned, turn_meets_once}.

namespace TedToolkit.Geometry;

/// <summary>One move of a tool along a path, preserving the orientation of the tool.</summary>
public abstract record SweptVolumeMove
{
    private SweptVolumeMove() { }

    /// <summary>Translates the tool by a vector in model units.</summary>
    /// <param name="By">A finite, nonzero displacement.</param>
    public sealed record Line(Vector3d By) : SweptVolumeMove;

    /// <summary>Carries the tool's axis along a right-handed circular arc.</summary>
    /// <param name="Center">A point on the axis of the turn.</param>
    /// <param name="Axis">A nonzero direction parallel to the tool's axis.</param>
    /// <param name="AngleRadians">A positive angle smaller than one revolution.</param>
    public sealed record Arc(Point3d Center, Vector3d Axis, double AngleRadians) : SweptVolumeMove;
}

public sealed partial class Brep
{
    /// <summary>Constructs the union of successive swept volumes without rotating the tool.</summary>
    /// <param name="path">One or more straight displacements or circular moves, in traversal order.</param>
    /// <param name="cancellationToken">Cancels motion checks, boundary construction and union.</param>
    /// <returns>The material swept from the initial placement through the last move.</returns>
    /// <remarks>Each move starts at the preceding move's endpoint. A capped circular cylinder can
    /// travel in the plane perpendicular to its axis. A turn must have a nonoverlapping circular
    /// envelope. Other supported convex solids can follow a sequence of straight displacements
    /// when the swept solids can be united.</remarks>
    /// <exception cref="ArgumentException">The path is empty or a move is invalid.</exception>
    /// <exception cref="NotSupportedException">The shape, motion or union cannot be certified.</exception>
    /// <exception cref="ArithmeticException">The path cannot be represented at the model's precision.</exception>
    /// <exception cref="InvalidOperationException">The result fails solid validation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep SweptVolumeAlong(ReadOnlySpan<SweptVolumeMove> path, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (path.IsEmpty)
            throw new ArgumentException("A swept path requires at least one move.", nameof(path));
        if (path is [SweptVolumeMove.Line only])
            return SweptVolume(only.By, cancellationToken);

        if ((_faces.Length, _edges.Length, _vertices.Length) != (3, 3, 2))
        {
            var placed = this;
            Brep? union = null;
            foreach (var piece in path)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ArgumentNullException.ThrowIfNull(piece);
                if (piece is not SweptVolumeMove.Line line)
                    throw new NotSupportedException("An arc requires a solid of revolution about a parallel axis.");
                var slide = placed.SweptVolume(line.By, cancellationToken);
                union = union is null ? slide : Boolean(union, slide, BrepBooleanOperation.Union,
                    cancellationToken: cancellationToken);
                placed = placed.Translate(line.By);
            }
            return union!;
        }

        if (_regions.Length != 2 || _shells.Length != 2 || GetMaterialCensus() != (1, 0) ||
            !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new NotSupportedException("A swept tool requires a single outward solid.");
        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var (frame, radius, height) = ReadSweepCylinder(tolerance, cancellationToken);
        var join = Math.Min(1e-7, tolerance / 10);
        var at = new Point2d();
        PlanarProfileRegion? material = null;
        // The transverse envelopes have identical cap levels. Union in their common
        // section keeps the shared half-discs internal at tangent line/arc junctions.
        foreach (var piece in path)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(piece);
            var loop = piece switch
            {
                SweptVolumeMove.Line line => Slide(line.By),
                SweptVolumeMove.Arc arc => Turn(arc),
                _ => throw new NotSupportedException("Unknown swept volume move."),
            };
            if (material is null)
                material = new(loop);
            else if (PlanarProfileBoolean.Combine([material], [new(loop)], PlanarBooleanOperation.Union,
                         Math.Max(1e-9, join), cancellationToken) is [var united])
                material = united;
            else
                throw new NotSupportedException("The swept sections do not form one connected region.");
        }
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepPrimitives.CreateProfilePrism(material!, frame, 0, height, join, tolerance).WithTolerance(Tolerance);
        if (!body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            throw new InvalidOperationException("The swept path does not enclose a valid outward solid.");
        return body;

        PlanarProfileLoop Slide(Vector3d displacement)
        {
            var local = frame.ToLocal(displacement);
            var length = local.Length;
            if (!(length > 0 && double.IsFinite(length)))
                throw new ArgumentOutOfRangeException(nameof(path), "A slide requires a finite nonzero displacement.");
            if (Math.Abs(local.Z) > 1e-12 * length || Math.Abs(local.Z) >= tolerance / 8)
                throw new NotSupportedException("A cylindrical slide must be perpendicular to the axis.");
            var previous = at;
            at = previous.Along(new(local.X, local.Y), 1);
            CheckScale(length, length);
            var right = new Vector2d(local.Y / length, -local.X / length);
            var angle = Math.Atan2(right.Y, right.X);
            return new([
                new ProfileLine(previous.Along(right, radius), at.Along(right, radius)),
                new ProfileArc(at, radius, angle, Math.PI),
                new ProfileLine(at.Along(right, -radius), previous.Along(right, -radius)),
                new ProfileArc(previous, radius, angle + Math.PI, Math.PI),
            ]);
        }

        PlanarProfileLoop Turn(SweptVolumeMove.Arc turn)
        {
            var angle = turn.AngleRadians;
            if (!turn.Center.IsFinite || !turn.Axis.TryNormalizeDirection(out var axis) ||
                !(angle > 0 && angle < Math.Tau))
                throw new ArgumentOutOfRangeException(nameof(path), "A turn requires a finite axis and less than one revolution.");
            var deviation = axis.Cross(frame.ZAxis).Length;
            if (deviation > 1e-9)
                throw new NotSupportedException("A circular move requires a parallel axis of revolution.");
            var local = frame.ToLocal(turn.Center);
            var center = new Point2d(local.X, local.Y);
            var previous = at;
            var radial = previous.OffsetFrom(center);
            var distance = radial.Length;
            if (!(distance > radius * (1 + 1e-9) &&
                  angle + 2 * Math.Asin(radius / distance) < Math.Tau * (1 - 1e-9)))
                throw new NotSupportedException("The turn cannot certify a single embedded envelope.");
            if (!(deviation * (distance + Math.Abs(local.Z) + height) < tolerance / 8))
                throw new ArithmeticException("The turn cannot preserve the cap levels at this precision.");
            var sweep = Math.CopySign(angle, axis.Dot(frame.ZAxis));
            var start = Math.Atan2(radial.Y, radial.X);
            var offset = Math.CopySign(radius, sweep);
            var cap = start + (sweep < 0 ? Math.PI : 0);
            at = center.Along(radial.Rotate(sweep), 1);
            CheckScale(distance, distance * angle);
            return new([
                new ProfileArc(center, distance + offset, start, sweep),
                new ProfileArc(at, radius, cap + sweep, Math.PI),
                new ProfileArc(center, distance - offset, start + sweep, -sweep),
                new ProfileArc(previous, radius, cap + Math.PI, Math.PI),
            ]);
        }

        void CheckScale(double span, double travel)
        {
            var scale = Math.Max(Math.Max(height, 2 * radius), Math.Max(span, frame.Origin.MaximumMagnitude));
            var resolution = Math.ScaleB(Math.Max(scale, at.OffsetFrom(default).MaximumMagnitude), -43);
            if (!(resolution < tolerance / 8 && Math.Min(travel, radius) > Math.Max(1e-12, resolution)))
                throw new ArithmeticException("The tool motion cannot be resolved at this scale.");
        }
    }
}
