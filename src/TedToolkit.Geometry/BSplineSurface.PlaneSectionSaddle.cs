using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class PlaneSectionSearch
    {
        private bool TryTraceQuadraticSaddle(PlaneCell cell, PlaneField field, double roundoff)
        {
            var patch = ReadNaturalPlanePatch(cell, out var natural);
            var data = ReadField(patch, field);
            var size = data.Max(coefficient => Math.Abs(coefficient.Value));
            if (!(size > roundoff && double.IsFinite(size)))
                return false;

            var du = surface.DegreeU;
            var dv = surface.DegreeV;
            var f = At(0, 0);
            var ud = At(1, 0) - f;
            var vd = At(0, 1) - f;
            var d = du * ud;
            var e = dv * vd;
            var a = du == 1 ? 0 : (.5 * du * (du - 1)) * ((At(2, 0) - At(1, 0)) - ud);
            var b = (double)du * dv * ((At(1, 1) - At(1, 0)) - vd);
            var c = dv == 1 ? 0 : (.5 * dv * (dv - 1)) * ((At(0, 2) - At(0, 1)) - vd);
            var discriminant = (Interval)b * b - (Interval)4 * a * c;
            if (!(discriminant.Low > 0 && double.IsFinite(discriminant.High)))
                return false;

            var determinant = Math.FusedMultiplyAdd(-b, b, 4 * a * c);
            var center = new Point2d(Math.FusedMultiplyAdd(b, e, -2 * c * d) / determinant,
                Math.FusedMultiplyAdd(b, d, -2 * a * e) / determinant);
            var root = -.5 * (b + Math.CopySign(Math.Sqrt(-determinant), b));
            var directionA = Unit(new(root, a));
            var directionB = Unit(new(c, root));
            var normalA = new Vector2d(-directionA.Y, directionA.X);
            var normalB = new Vector2d(-directionB.Y, directionB.X);
            var uu = normalA.X * normalB.X;
            var uv = Math.FusedMultiplyAdd(normalA.X, normalB.Y, normalA.Y * normalB.X);
            var vv = normalA.Y * normalB.Y;
            var multiplier = Math.Abs(uu) >= Math.Max(Math.Abs(uv), Math.Abs(vv)) ? a / uu :
                Math.Abs(uv) >= Math.Abs(vv) ? b / uv : c / vv;
            if (!double.IsFinite(multiplier) || !double.IsFinite(center.X) || !double.IsFinite(center.Y) ||
                !CertifiesFactorization())
                return false;

            var bounds = cell.Bounds;
            var u = new ParameterInterval((bounds.Min.X - natural.Min.X) / natural.Width, (bounds.Max.X - natural.Min.X) / natural.Width);
            var v = new ParameterInterval((bounds.Min.Y - natural.Min.Y) / natural.Height, (bounds.Max.Y - natural.Min.Y) / natural.Height);
            EmitLine(directionA);
            EmitLine(directionB);
            return true;

            double At(int i, int j) => data[i * PatchCountV + j].Value / size;

            bool CertifiesFactorization()
            {
                // Compare the product of the recovered line equations
                // with every original Bernstein coefficient. A nearby
                // hyperbola must retain its own branches.
                var ka = 0 - (Interval)normalA.X * center.X - (Interval)normalA.Y * center.Y;
                var kb = 0 - (Interval)normalB.X * center.X - (Interval)normalB.Y * center.Y;
                var p00 = ka * kb;
                var p10 = ka * normalB.X + kb * normalA.X;
                var p01 = ka * normalB.Y + kb * normalA.Y;
                var p20 = (Interval)normalA.X * normalB.X;
                var p11 = (Interval)normalA.X * normalB.Y + (Interval)normalA.Y * normalB.X;
                var p02 = (Interval)normalA.Y * normalB.Y;
                var controls = patch.Controls;
                for (var i = 0; i <= du; i++)
                for (var j = 0; j <= dv; j++)
                {
                    var x = (Interval)i / du;
                    var y = (Interval)j / dv;
                    var x2 = du == 1 ? (Interval)0 : (Interval)i * (i - 1) / ((double)du * (du - 1));
                    var y2 = dv == 1 ? (Interval)0 : (Interval)j * (j - 1) / ((double)dv * (dv - 1));
                    var candidate = multiplier * (p00 + p10 * x + p01 * y + p20 * x2 + p11 * x * y + p02 * y2);
                    var index = i * PatchCountV + j;
                    var observed = (Interval)data[index].Value / size;
                    var allowed = Math.Min(128 * DropRoundoff, roundoff * controls[index].Weight / size);
                    if (!((observed - candidate).Magnitude <= allowed))
                        return false;
                }
                return true;
            }

            void EmitLine(Vector2d direction)
            {
                var from = double.NegativeInfinity;
                var to = double.PositiveInfinity;
                if (!SurfaceIntersections.ClipPlaneLineAxis(u, center.X, direction.X, ref from, ref to) ||
                    !SurfaceIntersections.ClipPlaneLineAxis(v, center.Y, direction.Y, ref from, ref to) ||
                    !(double.IsFinite(from) && double.IsFinite(to) && from <= to))
                    return;
                var eps = 64 * DropRoundoff * Math.Max(1, Math.Max(Math.Abs(from), Math.Abs(to)));
                if (to - from <= eps)
                    AddPoint(cell, Read((from + to) / 2));
                else if (from < -eps && to > eps)
                {
                    AddSegment(cell, f => Read(from * (1 - f)), false);
                    AddSegment(cell, f => Read(to * f), false);
                }
                else
                {
                    var start = Math.Abs(from) <= eps ? 0 : from;
                    var end = Math.Abs(to) <= eps ? 0 : to;
                    var interval = new ParameterInterval(start, end);
                    AddSegment(cell, f => Read(interval.Evaluate(f)), false);
                }

                Point2d Read(double t) => bounds.Clamp(ToSource(natural, Math.FusedMultiplyAdd(t, direction.X, center.X),
                    Math.FusedMultiplyAdd(t, direction.Y, center.Y)));
            }

            static Vector2d Unit(Vector2d direction)
            {
                var length = double.Hypot(direction.X, direction.Y);
                return new(direction.X / length, direction.Y / length);
            }
        }
    }
}
