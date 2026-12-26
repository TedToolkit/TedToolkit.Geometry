// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts adaptive cells, zero edges and critical contacts in ssi/src/trace2d.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A point where branches of the implicit section meet.</summary>
/// <param name="Parameters">The junction in original spline parameters.</param>
/// <param name="BranchExits">The exits of a small saddle box. Sections outside the box end at these parameters.</param>
public sealed record SplineImplicitJunction(Point2d Parameters, ReadOnlyMemory<Point2d> BranchExits);

/// <summary>The zero sections, isolated contacts and junctions of an implicit equation on a spline cell.</summary>
public sealed class SplineImplicitCellTrace
{
    internal SplineImplicitCellTrace(SplineImplicitSection[] sections, Point2d[] contacts, SplineImplicitJunction[] junctions) =>
        (Sections, IsolatedContacts, Junctions) = (sections, contacts, junctions);

    /// <summary>The bracketed sections outside any saddle boxes, including repeated zero edges.</summary>
    public ReadOnlyMemory<SplineImplicitSection> Sections { get; }

    /// <summary>The isolated contacts in the original spline parameters.</summary>
    public ReadOnlyMemory<Point2d> IsolatedContacts { get; }

    /// <summary>The junctions and their connection to adjacent sections.</summary>
    public ReadOnlyMemory<SplineImplicitJunction> Junctions { get; }
}

public readonly partial record struct SplineIntersectionBezierPiece
{
    /// <summary>Traces this cell against the equation of an untrimmed analytic support.</summary>
    /// <param name="support">The analytic support whose equation defines the zero set.</param>
    /// <param name="tolerance">The positive finite model distance for contact and feature resolution.</param>
    /// <param name="trace">The sections and contacts in this cell on success.</param>
    /// <param name="cancellationToken">Cancels subdivision and tracing.</param>
    /// <returns>True when the zero set was resolved, including an empty cell.</returns>
    /// <remarks>Coincident regions, unresolved higher-order contacts, and exhausted searches return false.
    /// A prepared analytic cell also refuses a nominally empty trace if the original-source zero set cannot be excluded,
    /// refuses a regular section whose entire solver cell misses the support by more than model tolerance, and refuses
    /// isolated contacts proved outside the model tolerance at their source UV.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryTraceImplicitCell(ISurface3d support, double tolerance, [NotNullWhen(true)] out SplineImplicitCellTrace? trace,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(support);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        return TryTraceImplicitCell(SplineIntersectionEquation.ReadAnalytic(support), tolerance, out trace, cancellationToken);
    }

    internal bool TryTraceImplicitCell(SplineIntersectionEquation equation, double tolerance,
        [NotNullWhen(true)] out SplineImplicitCellTrace? trace, CancellationToken cancellationToken)
    {
        trace = null;
        try
        {
            _ = ReadBezierCell();
            if (!equation.TryCompose(this, out var field))
                return false;
            if (!field.TryTraceCells(Surface, equation, tolerance, cancellationToken, out var candidate))
                return false;
            if ((!candidate.IsolatedContacts.IsEmpty || !candidate.Sections.IsEmpty) && ControlProof is { } proof &&
                equation.Analytic is { } support && AnalyticImplicitSupport.TryRead(support, out var analytic))
            {
                // A root elsewhere in the chart can mask a rounded crossing in a
                // separated descendant. Keep the full closed solver cell: even
                // the extent of a sweep can change on nominal projection.
                foreach (var section in candidate.Sections.Span)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!section.IsTangent && proof.ExcludesContact(field.Domain, section.SolverCell, analytic, tolerance))
                        return false;
                }
                foreach (var uv in candidate.IsolatedContacts.Span)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (proof.ExcludesContact(field.Domain, uv, analytic, tolerance))
                        return false;
                }
            }
            trace = candidate;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}

public sealed partial class SplineImplicitField
{
    internal bool TryTraceCells(BSplineSurface surface, SplineIntersectionEquation equation, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SplineImplicitCellTrace? trace)
    {
        trace = null;
        var size = surface.GetControlNetBounds().Size.Length;
        var resolution = Math.Min(1e-5 * size, tolerance);
        if (!_hasScale || !(resolution > 0 && double.IsFinite(size)) ||
            Polynomial.MaximumAbsoluteCoefficient <= RoundingThreshold * _coefficientScale)
            return false;
        var (min, max) = Polynomial.CoefficientBounds;
        var clear = RoundingThreshold * _coefficientScale;
        if ((min > clear || max < -clear) && !CanUseOneSignShortcut(cancellationToken))
            return false;
        var (field, poles) = DivideCollapsedEdges(surface);
        if (!new FieldTrace(surface, equation, Domain, tolerance, resolution, cancellationToken).Run(field, poles, out trace))
            return false;
        var consistent = trace.Sections.IsEmpty
            ? !trace.IsolatedContacts.IsEmpty || !trace.Junctions.IsEmpty || CanReturnEmptyAnalyticResult(cancellationToken)
            : CanReturnAnalyticSections(cancellationToken);
        if (!consistent)
        {
            trace = null;
            return false;
        }
        return true;
    }

    private sealed partial class FieldTrace(BSplineSurface surface, SplineIntersectionEquation equation, Bounds2d whole,
        double tolerance, double resolution, CancellationToken cancellationToken)
    {
        private readonly Stack<Cell> _work = new();
        private readonly List<SplineImplicitSection> _sections = [];
        private readonly List<Point2d> _contacts = [];
        private readonly List<SplineImplicitJunction> _junctions = [];

        internal bool Run(SplineImplicitField initial, Point2d[] poles, [NotNullWhen(true)] out SplineImplicitCellTrace? trace)
        {
            trace = null;
            _work.Push(new(initial, 0, false, null, false));
            var budget = 100_000;
            while (_work.TryPop(out var cell))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--budget < 0)
                    return false;
                var field = cell.Field;
                if (field.TryGetMonotoneSections(null, out var monotone, cancellationToken))
                {
                    _sections.AddRange(monotone);
                    continue;
                }
                if (!cell.Divided && cell.Depth <= 4 && TryDivideZeroEdges(cell))
                    continue;

                var free = cell.Free;
                var open = cell.Open;
                if (!free && open is null)
                {
                    var kind = field.Polynomial.ClassifyCriticalPoint(out var critical, field._coefficientScale);
                    if (kind == BernsteinCriticalPointKind.None)
                        free = true;
                    else if (kind != BernsteinCriticalPointKind.Unresolved)
                    {
                        var uv = Map(field.Domain, critical.Parameters);
                        var value = field.Polynomial.Evaluate(critical.Parameters.X, critical.Parameters.Y);
                        var jet = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                        var contact = ClassifyContact(field, critical, kind, value, jet, out var valid);
                        if (!valid)
                            return false;
                        switch (contact)
                        {
                            case Contact.Apart:
                                continue;
                            case Contact.Touch:
                                if (!_contacts.Any(existing => SameParameters(existing, uv)))
                                    _contacts.Add(uv);
                                continue;
                            case Contact.Crossing:
                                if (!SplitAtSaddle(cell, critical, jet.DerivativeU.Length, jet.DerivativeV.Length))
                                    return false;
                                continue;
                            case Contact.Open:
                                open = uv;
                                break;
                        }
                    }
                    else if (TryTraceQuadraticValleys(field) || TryTraceHigherOrderContact(field))
                    {
                        continue;
                    }
                }

                var bounds = field.Domain;
                var size = Math.Max(Evaluate(bounds.Min).OffsetFrom(Evaluate(bounds.Max)).Length,
                    Evaluate(new(bounds.Min.X, bounds.Max.Y)).OffsetFrom(Evaluate(new(bounds.Max.X, bounds.Min.Y))).Length);
                var clear = field._coefficientScale * RoundingThreshold;
                if (cell.Depth >= (free ? 60 : 40) || !(size > (free ? resolution / 64 : resolution)))
                {
                    if (free && field.Polynomial.MaximumAbsoluteCoefficient <= clear &&
                        _contacts.Any(uv => Evaluate(uv).OffsetFrom(Evaluate(bounds.Midpoint)).Length <= 2 * resolution))
                        continue;
                    return false;
                }
                if (!Subdivide(cell, free, open))
                    return false;
            }
            foreach (var pole in poles)
                ClassifyPole(pole);
            trace = new(_sections.ToArray(), _contacts.ToArray(), _junctions.ToArray());
            return true;
        }

        private Contact ClassifyContact(SplineImplicitField field, BernsteinSurfaceCriticalPoint critical,
            BernsteinCriticalPointKind kind, double value, (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) jet, out bool valid)
        {
            var saddle = kind == BernsteinCriticalPointKind.Saddle;
            var exact = Math.Abs(value) <= field._coefficientScale * RoundingThreshold;
            if (exact && saddle)
            {
                valid = true;
                return Contact.Crossing;
            }
            var mean = .5 * (critical.UU + critical.VV);
            var spread = double.Hypot(.5 * (critical.UU - critical.VV), critical.UV);
            var weaker = Math.Min(Math.Abs(mean + spread), Math.Abs(mean - spread));
            var units = jet.DerivativeU.Length * field.Domain.Width + jet.DerivativeV.Length * field.Domain.Height;
            var reach = Math.Sqrt(2 * Math.Abs(value) / weaker) * units;
            valid = double.IsFinite(value);
            if (saddle)
                return reach <= resolution ? Contact.Crossing : Contact.Open;

            var apart = kind == BernsteinCriticalPointKind.Minimum ? value > 0 : value < 0;
            if (!exact && !apart && !(reach <= resolution))
                return Contact.Open;
            var projected = equation.TryProject(jet.Point, out var foot);
            valid &= projected;
            if (projected && jet.Point.OffsetFrom(foot).Length <= tolerance)
                return Contact.Touch;
            if (apart)
                return Contact.Apart;
            // A coarse feature or rounding band must not invent a contact beyond the requested distance.
            valid = false;
            return Contact.Open;
        }

        private bool SplitAtSaddle(Cell cell, BernsteinSurfaceCriticalPoint critical, double speedU, double speedV)
        {
            var field = cell.Field;
            var origin = critical.Parameters;
            var clear = field._coefficientScale * RoundingThreshold;
            var curvature = double.Hypot(double.Hypot(critical.UU, critical.VV), Math.Sqrt(2) * critical.UV);
            if (!(curvature > 0 && double.IsFinite(curvature)))
                return false;
            var wide = 100 * Math.Sqrt(clear / curvature);
            var hs = Math.Max(wide, 2 * resolution / (speedU * field.Domain.Width));
            var ht = Math.Max(wide, 2 * resolution / (speedV * field.Domain.Height));
            var u = new ParameterInterval(Math.Max(0, origin.X - hs), Math.Min(1, origin.X + hs));
            var v = new ParameterInterval(Math.Max(0, origin.Y - ht), Math.Min(1, origin.Y + ht));
            var target = field.Polynomial.Restrict(u, v);
            var exits = new List<Point2d>(4);
            for (var edge = 0; edge < 4; edge++)
            {
                var fixedAxis = edge < 2 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
                var at = edge % 2;
                var row = target.GetIsoparametricCoefficients(fixedAxis, at);
                if (IsZeroRow(row, clear))
                    continue;
                if (!Bezier.TryFindBernsteinRoots(row, clear, out var roots))
                    return false;
                foreach (var x in roots)
                {
                    var q = edge < 2 ? new Point2d(u.Evaluate(at), v.Evaluate(x)) : new(u.Evaluate(x), v.Evaluate(at));
                    if (double.Hypot((q.X - origin.X) / hs, (q.Y - origin.Y) / ht) < .5)
                        continue;
                    var uv = Map(field.Domain, q);
                    if (!exits.Any(existing => SameParameters(existing, uv)))
                        exits.Add(uv);
                }
            }
            if (exits.Count == 0)
                return false;
            AddJunction(Map(field.Domain, origin), exits.ToArray());

            double[] cutsU = [0, u.Min, u.Max, 1];
            double[] cutsV = [0, v.Min, v.Max, 1];
            for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                if (i == 1 && j == 1 || cutsU[i + 1] <= cutsU[i] || cutsV[j + 1] <= cutsV[j])
                    continue;
                var partU = new ParameterInterval(cutsU[i], cutsU[i + 1]);
                var partV = new ParameterInterval(cutsV[j], cutsV[j + 1]);
                if (!Push(cell, field.Polynomial.Restrict(partU, partV), partU, partV, true, null))
                    return false;
            }
            return true;
        }

        private bool Subdivide(Cell cell, bool free, Point2d? open)
        {
            var (left, right) = cell.Field.Polynomial.Split(SurfaceParameterAxis.U, .5);
            var (ll, lh) = left.Split(SurfaceParameterAxis.V, .5);
            var (rl, rh) = right.Split(SurfaceParameterAxis.V, .5);
            return Push(cell, lh, new(0, .5), new(.5, 1), free, open) &&
                Push(cell, ll, new(0, .5), new(0, .5), free, open) &&
                Push(cell, rh, new(.5, 1), new(.5, 1), free, open) &&
                Push(cell, rl, new(.5, 1), new(0, .5), free, open);
        }

        private bool Push(Cell parent, BernsteinSurfacePolynomial polynomial, ParameterInterval u, ParameterInterval v, bool free, Point2d? open)
        {
            var field = parent.Field;
            var bounds = new Bounds2d(field.Domain.U.Evaluate(u.Min), field.Domain.V.Evaluate(v.Min),
                field.Domain.U.Evaluate(u.Max), field.Domain.V.Evaluate(v.Max));
            if (!(bounds.Width > 0 && bounds.Height > 0))
                return false;
            if (open is { } uv && !bounds.Contains(uv))
            {
                open = null;
                free = true;
            }
            var child = new SplineImplicitField(polynomial, bounds, field._hasScale,
                u.Max < 1 || field._continuesAfterU, v.Max < 1 || field._continuesAfterV, field._coefficientScale);
            _work.Push(new(child, parent.Depth + 1, free, open, Divided: false));
            return true;
        }

        private void AddJunction(Point2d uv, Point2d[] exits)
        {
            for (var i = 0; i < _junctions.Count; i++)
            {
                var joint = _junctions[i];
                if (!SameParameters(joint.Parameters, uv))
                    continue;
                if (exits.Length > 0)
                {
                    var merged = joint.BranchExits.ToArray().ToList();
                    foreach (var q in exits)
                        if (!merged.Any(existing => SameParameters(existing, q)))
                            merged.Add(q);
                    _junctions[i] = joint with { BranchExits = merged.ToArray() };
                }
                return;
            }
            _junctions.Add(new(uv, exits));
        }

        private bool SameParameters(Point2d a, Point2d b) =>
            Math.Abs(a.X - b.X) <= 1e-12 * whole.Width && Math.Abs(a.Y - b.Y) <= 1e-12 * whole.Height;

        private Point3d Evaluate(Point2d uv) => surface.Evaluate(uv.X, uv.Y);

        private static bool IsZeroRow(ReadOnlySpan<double> row, double clear)
        {
            foreach (var value in row)
                if (Math.Abs(value) > clear)
                    return false;
            return true;
        }

        private static Point2d Map(Bounds2d bounds, Point2d uv) => new(bounds.U.Evaluate(uv.X), bounds.V.Evaluate(uv.Y));

        private readonly record struct Cell(SplineImplicitField Field, int Depth, bool Free, Point2d? Open, bool Divided);
        private enum Contact { Apart, Touch, Crossing, Open }
    }
}
