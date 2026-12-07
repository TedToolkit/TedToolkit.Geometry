// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source edits in curve/projected_curve.rs.

namespace TedToolkit.Geometry;

public sealed partial class ProjectedCurve3d
{
    /// <summary>Extracts a finite portion of the curve in its original parameterization.</summary>
    /// <param name="interval">A finite interval of positive width within the current domain.</param>
    /// <returns>A projection of the extracted source. The new endpoints use their in-domain limits.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid or extends past the domain.</exception>
    /// <exception cref="ArithmeticException">The source slice cannot be represented in double precision.</exception>
    public ProjectedCurve3d Extract(ParameterInterval interval)
    {
        ValidateWidth(interval, nameof(interval));
        if (!(DomainStart <= interval.Min && interval.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return WithSource(SourceCurve switch
        {
            BSplineCurve spline => spline.Extract(interval),
            HomogeneousBSplineCurve spline => spline.Extract(interval),
            CurveOnSurface trace => trace.Extract(interval),
            OffsetCurve3d offset => offset.Trim(interval),
            ProjectedCurve3d projected => projected.Extract(interval),
            LineSegment3d line => line.ToBSplineCurve(interval),
            _ => new MappedParameterCurve3d(SourceCurve, interval, interval, reversed: false),
        });
    }

    /// <summary>Resolves a trim in source parameters without editing the projection or its source.</summary>
    /// <inheritdoc cref="BSplineCurve.GetTrimInterval" path="/param | /returns | /exception"/>
    /// <remarks>For a source without a spline trim, the requested interval is retained within its domain.</remarks>
    public ParameterInterval GetTrimInterval(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        SourceCurve switch
        {
            BSplineCurve spline => spline.GetTrimInterval(interval, zoneTolerance),
            HomogeneousBSplineCurve spline => spline.GetTrimInterval(interval, zoneTolerance),
            CurveOnSurface trace => trace.GetTrimInterval(interval, zoneTolerance),
            ProjectedCurve3d projected => projected.GetTrimInterval(interval, zoneTolerance),
            _ => ResolveExactTrim(interval, zoneTolerance),
        };

    /// <summary>Trims the source using its trim policy and retains the same projection.</summary>
    /// <inheritdoc cref="GetTrimInterval" path="/param | /exception"/>
    /// <returns>A projection of the trimmed source, or this instance for an unchanged source.</returns>
    public ProjectedCurve3d Trim(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        SourceCurve switch
        {
            BSplineCurve spline => WithSource(spline.Trim(interval, zoneTolerance)),
            HomogeneousBSplineCurve spline => WithSource(spline.Trim(interval, zoneTolerance)),
            CurveOnSurface trace => WithSource(trace.Trim(interval, zoneTolerance)),
            ProjectedCurve3d projected => WithSource(projected.Trim(interval, zoneTolerance)),
            _ => TrimExact(ResolveExactTrim(interval, zoneTolerance)),
        };

    private ParameterInterval ResolveExactTrim(ParameterInterval interval, double zoneTolerance)
    {
        SplineTrim.ValidateTolerance(zoneTolerance);
        ValidateWidth(interval, nameof(interval));
        if (interval.Min <= DomainStart && DomainEnd <= interval.Max)
            return new(DomainStart, DomainEnd);
        if (interval.Min < DomainStart || interval.Max > DomainEnd)
            throw new ArgumentOutOfRangeException(nameof(interval));
        return interval;
    }

    private ProjectedCurve3d TrimExact(ParameterInterval interval) =>
        interval.Min == DomainStart && interval.Max == DomainEnd ? this : Extract(interval);

    /// <summary>Reverses traversal while keeping the same projection.</summary>
    /// <exception cref="InvalidOperationException">The source has no finite domain to reflect.</exception>
    /// <exception cref="ArithmeticException">The reflected source would merge distinct knots.</exception>
    public ProjectedCurve3d Reverse() => SourceCurve switch
    {
        Line3d line => WithSource(new Line3d(line.Origin, line.Direction.Scale(-1))),
        ProjectedCurve3d projected => WithSource(projected.Reverse()),
        _ => Reverse(ReadFiniteDomain()).Curve,
    };

    /// <summary>Reverses traversal and reflects the supplied interval by the same parameter map.</summary>
    /// <param name="interval">An interval with finite ordered endpoints.</param>
    /// <returns>The reversed projection and the reflected interval in increasing order.</returns>
    /// <exception cref="ArgumentException">The interval is invalid.</exception>
    /// <exception cref="InvalidOperationException">The source has no finite domain to reflect.</exception>
    /// <exception cref="ArithmeticException">The reflected source or interval cannot be represented.</exception>
    public (ProjectedCurve3d Curve, ParameterInterval Interval) Reverse(ParameterInterval interval)
    {
        var (source, mapped) = SourceCurve switch
        {
            BSplineCurve spline => AsCurve(spline.Reverse(interval)),
            HomogeneousBSplineCurve spline => AsCurve(spline.Reverse(interval)),
            CurveOnSurface trace => AsCurve(trace.Reverse(interval)),
            ProjectedCurve3d projected => AsCurve(projected.Reverse(interval)),
            _ => ReverseOther(interval),
        };
        return (WithSource(source), mapped);

        static (ICurve3d, ParameterInterval) AsCurve<T>((T Curve, ParameterInterval Interval) pair) where T : ICurve3d =>
            (pair.Curve, pair.Interval);
    }

    /// <summary>Affinely maps the source domain to a new interval while keeping the same projection.</summary>
    /// <param name="domain">A new interval of finite positive width.</param>
    /// <returns>The reparameterized curve, or this instance when the domain is unchanged.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The target domain is invalid.</exception>
    /// <exception cref="InvalidOperationException">The source does not have a finite domain of positive width.</exception>
    /// <exception cref="ArithmeticException">The map would merge distinct knots or exceed the finite range.</exception>
    public ProjectedCurve3d Reparameterize(ParameterInterval domain)
    {
        ValidateWidth(domain, nameof(domain));
        var previous = ReadFiniteDomain();
        if (domain == previous)
            return this;
        return WithSource(SourceCurve switch
        {
            BSplineCurve spline => spline.Reparameterize(domain),
            HomogeneousBSplineCurve spline => spline.Reparameterize(domain),
            CurveOnSurface trace => trace.Reparameterize(domain),
            ProjectedCurve3d projected => projected.Reparameterize(domain),
            LineSegment3d line => BSplineCurve.FromControlNet(1, [line.Start, line.End],
                [domain.Min, domain.Min, domain.Max, domain.Max]),
            _ => new MappedParameterCurve3d(SourceCurve, previous, domain, reversed: false),
        });
    }

    private (ICurve3d Source, ParameterInterval Interval) ReverseOther(ParameterInterval interval)
    {
        if (SourceCurve is Line3d line)
            return (new Line3d(line.Origin, line.Direction.Scale(-1)),
                SplineKnots.ReverseCurveInterval([0, 0], interval));
        var domain = ReadFiniteDomain();
        var mapped = SplineKnots.ReverseCurveInterval([domain.Min, domain.Max], interval);
        return (SourceCurve switch
        {
            LineSegment3d segment => new LineSegment3d(segment.End, segment.Start),
            OffsetCurve3d offset => offset.Reverse(),
            _ => new MappedParameterCurve3d(SourceCurve, domain, domain, reversed: true),
        }, mapped);
    }

    private ParameterInterval ReadFiniteDomain()
    {
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        if (!(DomainStart < DomainEnd && double.IsFinite(domain.Length)))
            throw new InvalidOperationException("This edit requires a finite source domain of positive width.");
        return domain;
    }

    private static void ValidateWidth(ParameterInterval interval, string parameterName)
    {
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(parameterName);
    }

    internal ProjectedCurve3d WithSource(ICurve3d source) =>
        ReferenceEquals(source, SourceCurve) ? this : new(source, Projection, _normal, _direction, _usesStoredAxes);
}
