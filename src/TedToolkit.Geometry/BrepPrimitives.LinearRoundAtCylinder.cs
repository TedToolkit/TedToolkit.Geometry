namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateRoundAtCylinder(CylinderRoundBox box, RoundBand cone, BSplineSurface cylinder,
        RoundJunction join, CylinderRoundExit exit)
    {
        var (length, width, height, radius, _, _) = box;
        var far = length + radius;
        var boundary = new SolidBoundary();
        var floorA = boundary.AddVertex(new(0, 0, height));
        var floorB = boundary.AddVertex(new(length, 0, height));
        var floorC = boundary.AddVertex(new(far, radius, height));
        var floorD = boundary.AddVertex(new(far, width, height));
        var floorE = boundary.AddVertex(new(0, width, height));
        var sideA = boundary.AddVertex(cone.Surface.Evaluate(0, 0));
        var railA = boundary.AddVertex(cone.Surface.Evaluate(0, 1));
        var sideB = boundary.AddVertex(join.Edge.ControlPoints[0]);
        var meeting = boundary.AddVertex(join.Edge.ControlPoints[^1]);
        var topD = boundary.AddVertex(new(far, width, 0));
        var topE = boundary.AddVertex(new(0, width, 0));
        var cylinderEnd = exit == CylinderRoundExit.TopArc ? boundary.AddVertex(new(far, radius, 0)) : meeting;
        var railEnd = exit == CylinderRoundExit.EndPlane ? boundary.AddVertex(cone.Surface.Evaluate(1, 1)) : meeting;

        var floorAB = Line(floorA, floorB);
        var floorBC = boundary.AddSplineEdge(cylinder.CreateIsoCurveAtU(1), floorB, floorC);
        var floorCD = Line(floorC, floorD);
        var floorDE = Line(floorD, floorE);
        var floorEA = Line(floorE, floorA);
        var verticalA = Line(floorA, sideA);
        var verticalB = Line(floorB, sideB);
        var verticalC = Line(floorC, cylinderEnd);
        var verticalD = Line(floorD, topD);
        var verticalE = Line(floorE, topE);
        var topCD = Line(exit == CylinderRoundExit.EndPlane ? railEnd : cylinderEnd, topD);
        var topDE = Line(topD, topE);
        var topEA = Line(topE, railA);
        var leftCap = boundary.AddSplineEdge(cone.Surface.CreateIsoCurveAtU(0), sideA, railA);
        var sideRail = Line(sideA, sideB);
        var topRail = Line(railA, railEnd);
        var seam = boundary.AddSplineEdge(join.Edge, sideB, meeting);

        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        List<BrepEdgeId> top = [topDE, topEA, topRail, topCD];
        List<BrepEdgeId> right = [floorCD, verticalC, verticalD, topCD];
        var coneEnd = join.FirstTrim.ControlPoints[^1];
        var cylinderUv = join.SecondTrim.ControlPoints[^1];
        List<BrepEdgeUse> coneLoop =
        [
            new(leftCap, false, new LineSegment3d(default, new(1, 0, 0))),
            new(topRail, false, new LineSegment3d(new(1, 0, 0), new(1, 1, 0)))
        ];
        List<BrepEdgeUse> cylinderLoop = [new(seam, false, join.SecondTrim)];
        if (exit == CylinderRoundExit.TopArc)
        {
            var arc = cylinder.CreateIsoCurveAtU(0).Extract(new(cylinderUv.X, 1));
            var rim = boundary.AddSplineEdge(arc, meeting, cylinderEnd);
            top.Add(rim);
            cylinderLoop.Add(new(rim, false, IntervalTrim(cylinderUv, new(1, 0, 0), cylinderUv.X)));
        }
        else if (exit == CylinderRoundExit.EndPlane)
        {
            var arc = cone.Surface.CreateIsoCurveAtU(1).Extract(new(coneEnd.X, 1));
            var cap = boundary.AddSplineEdge(arc, meeting, railEnd);
            right.Add(cap);
            coneLoop.Add(new(cap, true, IntervalTrim(coneEnd, new(1, 1, 0), coneEnd.X)));
        }
        coneLoop.Add(new(seam, true, join.FirstTrim));
        coneLoop.Add(new(sideRail, true, new LineSegment3d(default, join.FirstTrim.ControlPoints[0])));
        cylinderLoop.Add(new(verticalC, true, new LineSegment3d(new(1, 1, 0), new(1, cylinderUv.Y, 0))));
        cylinderLoop.Add(new(floorBC, true, new LineSegment3d(new(0, 1, 0), new(1, 1, 0))));
        cylinderLoop.Add(new(verticalB, false, new LineSegment3d(new(0, 1, 0), join.SecondTrim.ControlPoints[0])));

        AddPlanarRoundFace(boundary, [floorEA, verticalA, leftCap, topEA, verticalE], MakeFrame(default, z, y), new(0, 0, height, width));
        AddPlanarRoundFace(boundary, right, MakeFrame(new(far, 0, 0), y, z), new(0, 0, width, height));
        AddPlanarRoundFace(boundary, [floorAB, verticalB, sideRail, verticalA], MakeFrame(default, x, z), new(0, 0, far, height));
        AddPlanarRoundFace(boundary, [floorDE, verticalE, topDE, verticalD], MakeFrame(new(0, width, 0), z, x), new(0, 0, height, far));
        AddPlanarRoundFace(boundary, top, MakeFrame(default, y, x), new(0, 0, width, far));
        AddPlanarRoundFace(boundary, [floorAB, floorBC, floorCD, floorDE, floorEA], MakeFrame(new(0, 0, height), x, y), new(0, 0, far, width));

        var cylinderFrame = MakeFrame(new(length, radius, 0), y.Scale(-1), x);
        boundary.AddLabeledFace(cylinder.SwapUV(), new CylinderFaceLabel(cylinderFrame, radius), cylinderLoop.ToArray());
        boundary.AddLabeledFace(cone.Surface.SwapUV(), cone.Label, coneLoop.ToArray());
        return boundary.Build();

        BrepEdgeId Line(BrepVertexId from, BrepVertexId to) =>
            boundary.AddEdge(new LineSegment3d(boundary.GetPoint(from), boundary.GetPoint(to)), new(0, 1), from, to);

        static BSplineCurve IntervalTrim(Point3d from, Point3d to, double begin) =>
            new(1, [from, to], [begin, begin, 1, 1]);
    }
}
