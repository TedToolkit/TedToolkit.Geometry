// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the station fit, smooth-joint anchors and control refinement in solidcore/src/sweep/loft_rails/warp.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static void RefineRailWarpProfiles(RailWire[] sections, int railCount, CancellationToken token)
    {
        var spans = Math.Max(8, railCount);
        for (var i = 0; i < sections[0].Curves.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var lead = sections[0].Curves[i];
            var raise = lead.Degree == 1 && lead.ControlPoints.Length == 2 &&
                (lead.Weights.IsEmpty || lead.Weights[0] == 1 && lead.Weights[1] == 1);
            var insertions = new List<double>(spans - 1);
            for (var j = 1; j < spans; j++)
            {
                var u = double.Lerp(lead.DomainStart, lead.DomainEnd, (double)j / spans);
                var location = lead.Knots.BinarySearch(u);
                if (location < 0)
                {
                    var index = ~location;
                    var slack = 1e-12 * (1 + Math.Abs(u));
                    if (u - lead.Knots[index - 1] > slack && lead.Knots[index] - u > slack)
                        insertions.Add(u);
                }
            }
            var knots = insertions.ToArray();
            foreach (var section in sections)
            {
                token.ThrowIfCancellationRequested();
                var curve = section.Curves[i];
                if (raise)
                    curve = curve.ElevateDegree(3);
                section.Curves[i] = knots.Length == 0 ? curve : curve.InsertKnots(knots);
            }
        }
    }

    private static Point3d EvaluateRailWire(BSplineCurve[] curves, double wireParameter)
    {
        var index = Math.Min((int)wireParameter, curves.Length - 1);
        var curve = curves[index];
        return curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, wireParameter - index));
    }

    private static BSplineCurve[] WarpRailStation(BSplineCurve[] station, double[] wireParameters,
        Point3d[] from, Point3d[] to, Vector3d normal, double size, CancellationToken token)
    {
        var sourceCenter = MeanGuidePoints(from);
        var targetCenter = MeanGuidePoints(to);
        var frame = Frame3d.FromPlane(normal, 0);
        var e1 = frame.XAxis;
        var e2 = frame.YAxis;
        var ss = 0d;
        var st = 0d;
        var tt = 0d;
        var bs = default(Vector3d);
        var bt = default(Vector3d);
        for (var i = 0; i < from.Length; i++)
        {
            var point = from[i].OffsetFrom(sourceCenter);
            var target = to[i].OffsetFrom(targetCenter);
            var s = point.Dot(e1);
            var t = point.Dot(e2);
            ss += s * s;
            st += s * t;
            tt += t * t;
            bs = bs.Add(target.Scale(s));
            bt = bt.Add(target.Scale(t));
        }
        var determinant = ss * tt - st * st;
        var spread = ss + tt;
        if (!(determinant > 1e-10 * Math.Max(spread * spread, 1e-300) && double.IsFinite(determinant)))
            throw new ArgumentException("Three or more rails must guide locations that span the station plane.");
        var u = bs.Scale(tt).Subtract(bt.Scale(st)).Divide(determinant);
        var v = bt.Scale(ss).Subtract(bs.Scale(st)).Divide(determinant);
        var placed = Array.ConvertAll(station, curve => MapProfile(curve, Affine));
        var at = Array.ConvertAll(wireParameters, wire => EvaluateRailWire(placed, wire));
        var residual = new Vector3d[from.Length];
        for (var i = 0; i < residual.Length; i++)
            residual[i] = to[i].OffsetFrom(at[i]);
        var floor = 1e-9 * Math.Max(size, 1e-9);
        return residual.All(value => value.Length <= floor) ? placed :
            CorrectRailStation(placed, wireParameters, at, residual, floor, token);

        Point3d Affine(Point3d point)
        {
            var offset = point.OffsetFrom(sourceCenter);
            return targetCenter.Along(u, offset.Dot(e1)).Along(v, offset.Dot(e2)).Along(normal, offset.Dot(normal));
        }

        static Point3d MeanGuidePoints(Point3d[] points)
        {
            var anchor = points[0];
            var offset = default(Vector3d);
            foreach (var point in points)
                offset = offset.Add(point.OffsetFrom(anchor).Divide(points.Length));
            return anchor.Along(offset, 1);
        }
    }

    private static BSplineCurve[] CorrectRailStation(BSplineCurve[] placed, double[] wireParameters, Point3d[] guides,
        Vector3d[] residual, double floor, CancellationToken token)
    {
        var width = 0d;
        for (var i = 0; i < guides.Length; i++)
        {
            var nearest = double.PositiveInfinity;
            for (var j = 0; j < guides.Length; j++)
                if (j != i)
                    nearest = Math.Min(nearest, guides[i].OffsetFrom(guides[j]).Length);
            width += nearest / guides.Length;
        }
        width = Math.Max(width, floor);
        var controlAnchors = ReadRailWarpAnchors(placed, floor);
        var field = new BSplineCurve[placed.Length];
        var system = new DenseMatrix(guides.Length, guides.Length);
        for (var j = 0; j < guides.Length; j++)
        {
            token.ThrowIfCancellationRequested();
            for (var i = 0; i < field.Length; i++)
            {
                var rim = placed[i];
                var controls = new Point3d[rim.ControlPoints.Length];
                for (var p = 0; p < controls.Length; p++)
                    controls[p] = new(WeightAt(rim.ControlPoints[p], guides[j], controlAnchors[i][p]), 0, 0);
                field[i] = BSplineCurve.FromControlNet(rim.Degree, controls, rim.Knots, rim.Weights);
            }
            for (var i = 0; i < guides.Length; i++)
                system[i, j] = EvaluateRailWire(field, wireParameters[i]).X;
        }
        if (system.FactorLu(out var factor) != LinearSolveStatus.Success || factor is null)
            throw new ArgumentException("The station correction field cannot distinguish the guide locations.");
        var x = Solve(Array.ConvertAll(residual, value => value.X));
        var y = Solve(Array.ConvertAll(residual, value => value.Y));
        var z = Solve(Array.ConvertAll(residual, value => value.Z));
        var output = new BSplineCurve[placed.Length];
        for (var i = 0; i < output.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var rim = placed[i];
            var controls = rim.ControlPoints.ToArray();
            for (var p = 0; p < controls.Length; p++)
            {
                var point = controls[p];
                var change = default(Vector3d);
                for (var j = 0; j < guides.Length; j++)
                    change = change.Add(new Vector3d(x[j], y[j], z[j]).Scale(WeightAt(point, guides[j], controlAnchors[i][p])));
                controls[p] = point.Along(change, 1);
            }
            output[i] = BSplineCurve.FromControlNet(rim.Degree, controls, rim.Knots, rim.Weights);
        }
        return output;

        double[] Solve(double[] component)
        {
            if (factor.Solve(component, component) != LinearSolveStatus.Success)
                throw new ArithmeticException("The station correction weights cannot be solved.");
            return component;
        }

        double WeightAt(Point3d point, Point3d center, Point3d? anchor)
        {
            var offset = (anchor ?? point).OffsetFrom(center).Divide(width);
            var squared = 1 + offset.LengthSquared;
            var factor = anchor is { } p ? 1 - offset.Dot(point.OffsetFrom(p).Divide(width)) / squared : 1;
            return factor / Math.Sqrt(squared);
        }
    }

    private readonly record struct RailWarpControl(int Curve, int Index);
    private readonly record struct RailWarpJoint(RailWarpControl Before, RailWarpControl Center, RailWarpControl After);

    private static Point3d?[][] ReadRailWarpAnchors(BSplineCurve[] curves, double floor)
    {
        var anchors = Array.ConvertAll(curves, curve => new Point3d?[curve.ControlPoints.Length]);
        var fixedPoints = Array.ConvertAll(curves, curve => new bool[curve.ControlPoints.Length]);
        var uses = Array.ConvertAll(curves, curve => new int[curve.ControlPoints.Length]);
        var joints = new List<RailWarpJoint>();
        for (var c = 0; c < curves.Length; c++)
        {
            var curve = curves[c];
            fixedPoints[c][0] = fixedPoints[c][^1] = true;
            var knots = curve.Knots;
            for (var j = curve.Degree + 1; j < curve.ControlPoints.Length;)
            {
                var end = j + 1;
                while (end < knots.Length && knots[j] == knots[end])
                    end++;
                if (end - j == curve.Degree)
                    AddJoint(new(c, j - 2), new(c, j - 1), new(c, j));
                j = end;
            }
            var next = (c + 1) % curves.Length;
            var count = curve.ControlPoints.Length;
            var other = curves[next].ControlPoints;
            if (count >= 3 && other.Length >= 3 && curve.ControlPoints[^1].OffsetFrom(other[0]).Length <= floor)
                AddJoint(new(c, count - 2), new(c, count - 1), new(next, 1));
        }
        foreach (var joint in joints)
        {
            SetAnchor(joint.Before, Point(joint.Center));
            SetAnchor(joint.After, Point(joint.Center));
        }
        return anchors;

        Point3d Point(RailWarpControl control) => curves[control.Curve].ControlPoints[control.Index];

        void AddJoint(RailWarpControl before, RailWarpControl mid, RailWarpControl after)
        {
            var a = Point(mid).OffsetFrom(Point(before));
            var b = Point(after).OffsetFrom(Point(mid));
            if (a.Length <= floor || b.Length <= floor || a.Dot(b) <= 0 || a.Cross(b).Length > 1e-6 * a.Length * b.Length)
                return;
            fixedPoints[mid.Curve][mid.Index] = true;
            uses[before.Curve][before.Index]++;
            uses[after.Curve][after.Index]++;
            joints.Add(new(before, mid, after));
        }

        void SetAnchor(RailWarpControl side, Point3d point)
        {
            if (!fixedPoints[side.Curve][side.Index] && uses[side.Curve][side.Index] == 1)
                anchors[side.Curve][side.Index] = point;
        }
    }
}
