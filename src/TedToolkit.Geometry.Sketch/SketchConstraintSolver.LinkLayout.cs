using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct LinkCurve(SketchCurveRef2d Address, int[] Points, int Start = -1, int End = -1,
        int Center = -1, double Radius = 0);

    private static List<LinkCurve> DescribeLinkCurves(SketchSolveRequest2d geometry, CancellationToken cancellationToken)
    {
        var count = geometry.Points.Length;
        var curves = new List<LinkCurve>();
        for (var index = 0; index < geometry.Segments.Length; index++)
        {
            var segment = geometry.Segments[index];
            Add(new(new(SketchCurveKind2d.Segment, index), [segment.Start, segment.End], segment.Start, segment.End));
        }
        for (var index = 0; index < geometry.Circles.Length; index++)
        {
            var circle = geometry.Circles[index];
            Add(new(new(SketchCurveKind2d.Circle, index), [circle.Center], Center: circle.Center, Radius: circle.Radius));
        }
        for (var index = 0; index < geometry.Arcs.Length; index++)
        {
            var arc = geometry.Arcs[index];
            var radius = (uint)arc.Center < (uint)count && (uint)arc.Start < (uint)count
                ? geometry.Points[arc.Center].Position.DistanceTo(geometry.Points[arc.Start].Position) : 0;
            Add(new(new(SketchCurveKind2d.Arc, index), [arc.Center, arc.Start, arc.End],
                arc.IsReversed ? arc.End : arc.Start, arc.IsReversed ? arc.Start : arc.End, arc.Center, radius));
        }
        for (var index = 0; index < geometry.Conics.Length; index++)
        {
            var conic = geometry.Conics[index];
            Add(new(new(SketchCurveKind2d.Conic, index), [conic.Start, conic.Apex, conic.End], conic.Start, conic.End));
        }
        for (var index = 0; index < geometry.Ellipses.Length; index++)
        {
            var ellipse = geometry.Ellipses[index];
            Add(new(new(SketchCurveKind2d.Ellipse, index), [ellipse.Center, ellipse.MajorAxisEnd], Center: ellipse.Center,
                Radius: ellipse.MinorRadius));
        }
        for (var index = 0; index < geometry.ControlSplines.Length; index++)
        {
            var spline = geometry.ControlSplines[index];
            AddSpline(new(SketchCurveKind2d.ControlSpline, index), spline.Points.AsSpan(), [], spline.IsPeriodic);
        }
        for (var index = 0; index < geometry.FitSplines.Length; index++)
        {
            var spline = geometry.FitSplines[index];
            AddSpline(new(SketchCurveKind2d.FitSpline, index), spline.Points.AsSpan(), spline.TangentHandles.AsSpan(), spline.IsPeriodic);
        }
        return curves;

        void AddSpline(SketchCurveRef2d address, ReadOnlySpan<int> points, ReadOnlySpan<int> handles, bool closed)
        {
            if (points.Length < 2)
                throw new ArgumentException("A projected spline must have two or more defining points.", nameof(geometry));
            var indices = new int[points.Length + handles.Length];
            points.CopyTo(indices);
            handles.CopyTo(indices.AsSpan(points.Length));
            Add(new(address, indices, closed ? -1 : points[0], closed ? -1 : points[^1]));
        }

        void Add(LinkCurve curve)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var point in curve.Points)
                if ((uint)point >= (uint)count)
                    throw new ArgumentOutOfRangeException(nameof(geometry), "A linked or authored curve refers to an unknown point.");
            curves.Add(curve);
        }
    }

    private sealed class LinkGeometryBuilder
    {
        public List<SketchPoint2d> Points { get; } = [];
        private readonly List<SketchSegment2d> _segments = [];
        private readonly List<SketchCircle2d> _circles = [];
        private readonly List<SketchArc2d> _arcs = [];
        private readonly List<SketchConic2d> _conics = [];
        private readonly List<SketchEllipse2d> _ellipses = [];
        private readonly List<SketchControlSpline2d> _controls = [];
        private readonly List<SketchFitSpline2d> _fits = [];

        public SketchCurveRef2d AddArc(SketchArc2d arc)
        {
            var index = _arcs.Count;
            _arcs.Add(arc);
            return new(SketchCurveKind2d.Arc, index);
        }

        public SketchCurveRef2d Append(SketchSolveRequest2d source, SketchCurveRef2d address, Func<int, int> point, bool linked)
        {
            var index = address.Index;
            switch (address.Kind)
            {
                case SketchCurveKind2d.Segment:
                    var segment = source.Segments[index];
                    return Add(_segments, new(point(segment.Start), point(segment.End)));
                case SketchCurveKind2d.Circle:
                    var circle = source.Circles[index];
                    return Add(_circles, circle with { Center = point(circle.Center), IsFixed = linked || circle.IsFixed });
                case SketchCurveKind2d.Arc:
                    var arc = source.Arcs[index];
                    return Add(_arcs, arc with
                    {
                        Center = point(arc.Center), Start = point(arc.Start), End = point(arc.End), IsFixed = linked || arc.IsFixed,
                    });
                case SketchCurveKind2d.Conic:
                    var conic = source.Conics[index];
                    return Add(_conics, conic with { Start = point(conic.Start), Apex = point(conic.Apex), End = point(conic.End) });
                case SketchCurveKind2d.Ellipse:
                    var ellipse = source.Ellipses[index];
                    return Add(_ellipses, ellipse with
                    {
                        Center = point(ellipse.Center), MajorAxisEnd = point(ellipse.MajorAxisEnd), IsFixed = linked || ellipse.IsFixed,
                    });
                case SketchCurveKind2d.ControlSpline:
                    var control = source.ControlSplines[index];
                    return Add(_controls, control with { Points = Remap(control.Points), IsFixed = linked || control.IsFixed });
                case SketchCurveKind2d.FitSpline:
                    var fit = source.FitSplines[index];
                    return Add(_fits, fit with
                    {
                        Points = Remap(fit.Points), TangentHandles = Remap(fit.TangentHandles), IsFixed = linked || fit.IsFixed,
                    });
                default:
                    throw new ArgumentOutOfRangeException(nameof(address));
            }

            SketchCurveRef2d Add<T>(List<T> collection, T item)
            {
                var copy = collection.Count;
                collection.Add(item);
                return new(address.Kind, copy);
            }

            ImmutableArray<int> Remap(ImmutableArray<int> values) =>
                values.IsDefaultOrEmpty ? values : [.. values.Select(point)];
        }

        public SketchSolveRequest2d ToRequest() => new(Points.ToArray())
        {
            Segments = _segments.ToArray(), Circles = _circles.ToArray(), Arcs = _arcs.ToArray(),
            Conics = _conics.ToArray(), Ellipses = _ellipses.ToArray(), ControlSplines = _controls.ToArray(), FitSplines = _fits.ToArray(),
        };
    }
}
