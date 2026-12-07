// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constrained corrector in intersect/surface_intersector/tangent_tracer.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private readonly record struct ContactPlane(Point3d Origin, Vector3d Normal);
    private readonly record struct HeldCoordinate(int Axis, double Value);
    private readonly record struct ContactCondition(SplineContactTraceMode Mode, double NormalSign,
        ContactPlane? Plane = null, HeldCoordinate? Hold = null, HeldCoordinate? OtherHold = null);

    private static double Coordinate(SectionUvPair site, int axis) => axis switch
    {
        0 => site.First.X,
        1 => site.First.Y,
        2 => site.Second.X,
        _ => site.Second.Y,
    };

    private static SectionUvPair SetCoordinate(SectionUvPair site, HeldCoordinate coordinate) => coordinate.Axis switch
    {
        0 => site with { First = site.First with { X = coordinate.Value } },
        1 => site with { First = site.First with { Y = coordinate.Value } },
        2 => site with { Second = site.Second with { X = coordinate.Value } },
        _ => site with { Second = site.Second with { Y = coordinate.Value } },
    };

    private sealed partial class SplineContactSearch(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance, CancellationToken cancellationToken,
        SplineSurfaceOverlap[]? coincidentCells = null)
    {
        private double? _size;
        private double Size => _size ??= GetSize();
        private double Tolerance => tolerance;
        private CancellationToken Cancellation => cancellationToken;

        public bool TryRead(SectionUvPair site, out ContactStation station) =>
            TryReadStation(first, firstDomain, second, secondDomain, site, out station);

        public bool Meets(SectionUvPair site) => SurfacesMeetAt(first, firstDomain, second, secondDomain, site);

        private double GetSize()
        {
            var a = first.GetControlNetBounds();
            var b = second.GetControlNetBounds();
            return a.Include(b.Min).Include(b.Max).Size.Length;
        }

        private SectionUvPair Clamp(SectionUvPair site) => new(firstDomain.Clamp(site.First), secondDomain.Clamp(site.Second));

        private ParameterInterval Range(int axis) => axis switch
        {
            0 => firstDomain.U,
            1 => firstDomain.V,
            2 => secondDomain.U,
            _ => secondDomain.V,
        };

        public bool TryCorrect(SectionUvPair seed, ContactCondition condition, out ContactStation solution)
        {
            solution = default;
            var size = Size;
            if (!(size > 0 && double.IsFinite(size)) || !TryRead(Clamp(seed), out var station))
                return false;

            Span<ContactEquation> rows = stackalloc ContactEquation[10];
            Span<ContactEquation> trialRows = stackalloc ContactEquation[10];
            var count = ReadEquations(station, condition, size, rows);
            var cost = SumSquares(rows[..count]);
            var lambda = 1e-3;
            var system = new DenseMatrix(4, 4);
            Span<double> step = stackalloc double[4];
            Span<double> gradient = stackalloc double[4];
            Span<double> diagonal = stackalloc double[4];
            for (var iteration = 0; iteration < 200 && cost > 0; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var maxDiagonal = FormNormalEquations(rows[..count], system, gradient, diagonal);
                var stepped = false;
                for (var retry = 0; retry < 12; retry++)
                {
                    for (var i = 0; i < 4; i++)
                        system[i, i] = diagonal[i] + lambda * (diagonal[i] + 1e-12 * maxDiagonal) + 1e-30;
                    if (system.Solve(gradient, step) is LinearSolveStatus.Success or LinearSolveStatus.RegularizedPivot)
                    {
                        var next = Clamp(Advance(station.Site, step, 1));
                        if (next.First.IsFinite && next.Second.IsFinite && next != station.Site && TryRead(next, out var trial))
                        {
                            var n = ReadEquations(trial, condition, size, trialRows);
                            var nextCost = SumSquares(trialRows[..n]);
                            if (nextCost < cost)
                            {
                                station = trial;
                                cost = nextCost;
                                trialRows[..n].CopyTo(rows);
                                lambda = Math.Max(lambda / 4, 1e-12);
                                stepped = true;
                                break;
                            }
                        }
                    }
                    lambda *= 8;
                }
                if (!stepped)
                    break;
            }

            if (!Satisfies(station))
                return false;
            var snapped = station.Site;
            if (condition.Hold is { } fixedAxis)
                snapped = SetCoordinate(snapped, fixedAxis);
            if (condition.OtherHold is { } otherAxis)
                snapped = SetCoordinate(snapped, otherAxis);
            if (snapped != station.Site && (!TryRead(snapped, out station) || !Satisfies(station)))
                return false;
            solution = station;
            return true;

            bool Satisfies(ContactStation candidate) => candidate.Gap.Length <= tolerance / 10 &&
                (condition.Mode != SplineContactTraceMode.Tangent || candidate.NormalGap(condition.NormalSign).Length <= TangentNormalLimit) &&
                (condition.Plane is not { } plane || Math.Abs(candidate.First.Point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance / 10) &&
                AtHold(candidate.Site, condition.Hold) && AtHold(candidate.Site, condition.OtherHold);

            static bool AtHold(SectionUvPair site, HeldCoordinate? hold) => hold is not { } h ||
                Math.Abs(Coordinate(site, h.Axis) - h.Value) <= 1e-9 * (1 + Math.Abs(h.Value));
        }

        private static SectionUvPair Advance(SectionUvPair site, ReadOnlySpan<double> rates, double fraction) => new(
            new(site.First.X + rates[0] * fraction, site.First.Y + rates[1] * fraction),
            new(site.Second.X + rates[2] * fraction, site.Second.Y + rates[3] * fraction));

        private static int ReadEquations(ContactStation station, ContactCondition condition, double size, Span<ContactEquation> rows)
        {
            const double normalWeight = .05;
            var a = station.First;
            var b = station.Second;
            WriteVectorRows(rows, station.Gap.Divide(size), a.U.Divide(size), a.V.Divide(size), b.U.Divide(-size), b.V.Divide(-size));
            var count = 3;
            if (condition.Mode == SplineContactTraceMode.Tangent)
            {
                var sign = -condition.NormalSign * normalWeight;
                WriteVectorRows(rows[count..], station.NormalGap(condition.NormalSign).Scale(normalWeight),
                    a.Nu.Scale(normalWeight), a.Nv.Scale(normalWeight), b.Nu.Scale(sign), b.Nv.Scale(sign));
                count += 3;
            }
            if (condition.Plane is { } plane)
            {
                var normal = plane.Normal;
                rows[count++] = new(a.Point.OffsetFrom(plane.Origin).Divide(size).Dot(normal),
                    a.U.Divide(size).Dot(normal), a.V.Divide(size).Dot(normal), 0, 0);
                rows[count++] = new(b.Point.OffsetFrom(plane.Origin).Divide(size).Dot(normal),
                    0, 0, b.U.Divide(size).Dot(normal), b.V.Divide(size).Dot(normal));
            }
            if (condition.Hold is { } hold)
                rows[count++] = HoldEquation(station, hold, size);
            if (condition.OtherHold is { } other)
                rows[count++] = HoldEquation(station, other, size);
            return count;
        }

        private static ContactEquation HoldEquation(ContactStation station, HeldCoordinate hold, double size)
        {
            var partial = hold.Axis switch { 0 => station.First.U, 1 => station.First.V, 2 => station.Second.U, _ => station.Second.V };
            var weight = Math.Max(1e-12, partial.Length) / size;
            var value = weight * (Coordinate(station.Site, hold.Axis) - hold.Value);
            return new(value, hold.Axis == 0 ? weight : 0, hold.Axis == 1 ? weight : 0,
                hold.Axis == 2 ? weight : 0, hold.Axis == 3 ? weight : 0);
        }

        private static void WriteVectorRows(Span<ContactEquation> rows, Vector3d value, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            rows[0] = new(value.X, a.X, b.X, c.X, d.X);
            rows[1] = new(value.Y, a.Y, b.Y, c.Y, d.Y);
            rows[2] = new(value.Z, a.Z, b.Z, c.Z, d.Z);
        }

        private static double SumSquares(ReadOnlySpan<ContactEquation> equations)
        {
            var sum = 0d;
            foreach (var row in equations)
                sum += row.Value * row.Value;
            return sum;
        }

        private static double FormNormalEquations(ReadOnlySpan<ContactEquation> rows, DenseMatrix system,
            Span<double> gradient, Span<double> diagonal)
        {
            var maximum = 0d;
            for (var i = 0; i < 4; i++)
            {
                var collect = 0d;
                foreach (var row in rows)
                    collect -= row[i] * row.Value;
                gradient[i] = collect;
                for (var j = 0; j <= i; j++)
                {
                    var product = 0d;
                    foreach (var row in rows)
                        product += row[i] * row[j];
                    system[i, j] = system[j, i] = product;
                }
                diagonal[i] = system[i, i];
                maximum = Math.Max(maximum, diagonal[i]);
            }
            return maximum;
        }

        private readonly record struct ContactEquation(double Value, double A, double B, double C, double D)
        {
            public double this[int axis] => axis switch { 0 => A, 1 => B, 2 => C, _ => D };
        }
    }
}
