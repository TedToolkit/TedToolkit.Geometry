// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts round solved surface admission in solidcore-cadir/src/geometry.rs.

using System.Diagnostics.CodeAnalysis;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private void ReadWholeSphere(string id, SphereSurface3d sphere, int[] pointLoops, bool reversed,
            double faceTolerance, double tolerance)
        {
            var lower = sphere.Frame.Origin.Along(sphere.Frame.ZAxis, -sphere.Radius);
            var upper = sphere.Frame.Origin.Along(sphere.Frame.ZAxis, sphere.Radius);
            int? south = null, north = null;
            foreach (var index in pointLoops)
            {
                var vertex = _vertices[index];
                var point = Read(vertex.Point);
                var reach = Math.Max(tolerance, vertex.Tolerance);
                var fromSouth = point.OffsetFrom(lower).Length;
                var fromNorth = point.OffsetFrom(upper).Length;
                if (fromSouth <= reach && fromSouth < fromNorth && south is null)
                    south = index;
                else if (fromNorth <= reach && fromNorth < fromSouth && north is null)
                    north = index;
                else
                    throw new JsonException($"CADIR sphere '{id}' does not have distinct pole bounds.");
            }
            var lowerVertex = south ?? AddPole(lower);
            var upperVertex = north ?? AddPole(upper);
            var label = new SphereFaceLabel(sphere.Frame, sphere.Radius);
            var form = SurfaceSplineForm.Create(label, new(0, -Math.PI / 2, Math.Tau, Math.PI / 2), tolerance);
            var domain = form.ModeledDomain;
            var (meridian, first) = form.CreateIsoTrimAtU(domain.Min.X);
            var (_, second) = form.CreateIsoTrimAtU(domain.Max.X);
            var interval = new ParameterInterval(meridian.DomainStart, meridian.DomainEnd);
            var edge = _edges.Count;
            _edges.Add(new(BrepConverter.WriteCurve(meridian), interval.Min, interval.Max, lowerVertex, upperVertex, false, null));
            _spatial.Add(new(meridian, interval));
            var loop = _loops.Count;
            _loops.Add(new([
                PoleTrim(lowerVertex, domain.Min.X, domain.Max.X, domain.Min.Y),
                new(edge, null, false, UvCurveConverter.ToRecord(second)),
                PoleTrim(upperVertex, domain.Max.X, domain.Min.X, domain.Max.Y),
                new(edge, null, true, UvCurveConverter.ToRecord(first)),
            ]));
            _faces.Add(BrepConverter.CreateAnalyticFace(form, [loop], reversed) with { Tolerance = faceTolerance });
            _faceOrigins.Add(id);

            int AddPole(Point3d point)
            {
                var index = _vertices.Count;
                _vertices.Add(new(Write(point), null));
                return index;
            }

            static TrimRecord PoleTrim(int vertex, double from, double to, double v) =>
                new(null, vertex, false, new SplineCurve2dRecord(1, [new(from, v), new(to, v)], [0, 0, 1, 1]));
        }

        private static (ISurface3d Surface, bool ReversesNormal) ReadAnalyticSurface(JsonElement geometry, string kind, string face)
        {
            switch (kind)
            {
                case "cylinder":
                    return (new CylinderSurface3d(ReadAxialFrame(geometry, "origin"), ReadNumber(Get(geometry, "radius"))), false);
                case "cone":
                    var radius = ReadNumber(Get(geometry, "radius"));
                    var halfAngle = ReadNumber(Get(geometry, "half_angle"));
                    if (ReadNumber(Get(geometry, "ratio")) != 1)
                        throw new NotSupportedException($"CADIR face '{face}' has an elliptic cone.");
                    var coneFrame = ReadAxialFrame(geometry, "origin");
                    return halfAngle == 0
                        ? (new CylinderSurface3d(coneFrame, radius), false)
                        : (new ConeSurface3d(coneFrame, radius, halfAngle), false);
                case "sphere":
                    var signedRadius = ReadNumber(Get(geometry, "radius"));
                    return (new SphereSurface3d(ReadAxialFrame(geometry, "center"), Math.Abs(signedRadius)), signedRadius < 0);
                case "torus":
                    var major = ReadNumber(Get(geometry, "major_radius"));
                    var minor = Math.Abs(ReadNumber(Get(geometry, "minor_radius")));
                    var torusFrame = ReadAxialFrame(geometry, "center");
                    if (major > minor)
                        return (new TorusSurface3d(torusFrame, major, minor), false);
                    if (!(major >= 0 && minor > 0))
                        throw new JsonException($"CADIR face '{face}' has invalid torus radii.");
                    // Revolving the meridian keeps either sheet when the tube intersects the axis.
                    var meridianCenter = torusFrame.Origin.Along(torusFrame.XAxis, major);
                    if (!Frame3d.TryCreate(meridianCenter, torusFrame.XAxis, torusFrame.ZAxis, out var meridian))
                        throw new ArithmeticException($"The CADIR torus '{face}' has an unrepresentable meridian frame.");
                    return (new PlacedRevolutionSurface3d(new Circle3d(meridian, minor), torusFrame.Origin,
                        torusFrame.ZAxis, Transform3d.Identity), false);
                default:
                    throw new NotSupportedException($"CADIR face '{face}' has an unsupported '{kind}' surface carrier.");
            }
        }

        private bool TryFlattenCone(ConeSurface3d cone, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> rings,
            int[] pointLoops, double tolerance, [NotNullWhen(true)] out PlanarSurface3d? plane, out bool reverses)
        {
            plane = null;
            reverses = false;
            var radius = (RoundedInterval)cone.RadiusAtOrigin;
            var slope = cone.Slope;
            var cotangent = ((RoundedInterval)1).TightDivide(slope).Magnitude;
            if (!(radius.TightMultiply(cotangent).High <= tolerance))
                return false;

            var frame = cone.Frame;
            var origin = new RoundedVector3d(frame.Origin);
            var axis = new RoundedVector3d(frame.ZAxis);
            var axisLength = axis.ScaledLength();
            var positive = new RoundedInterval(-1, -1);
            var negative = positive;
            var unresolved = -1d;
            foreach (var ring in rings)
            foreach (var edge in ring)
            {
                if (edge.Curve is not BSplineCurve { Degree: 1, IsClamped: true } line ||
                    line.DomainStart != edge.Interval.Min || line.DomainEnd != edge.Interval.Max)
                    return false;

                // On a full degree-one span, positive weights keep the whole edge on the segment between its controls.
                foreach (var control in line.ControlPoints)
                    if (!Include(control))
                        return false;
            }
            foreach (var vertex in pointLoops)
                if (!Include(Read(_vertices[vertex].Point)))
                    return false;

            var reach = Math.Max(Math.Max(positive.High, negative.High), unresolved);
            // The cone's height at either signed radius is bounded over the projected face by its boundary reach.
            if (!(reach >= 0 && radius.TightAdd(reach).TightMultiply(cotangent).High <= tolerance))
                return false;

            // SolidCore's flat_cone takes the orientation of the widest boundary section.
            if (positive.Low > Math.Max(negative.High, unresolved))
                reverses = true;
            else if (!(negative.Low > Math.Max(positive.High, unresolved)))
                return false;

            plane = new(frame.Origin, frame.XAxis, frame.YAxis);
            return true;

            bool Include(Point3d point)
            {
                var relative = new RoundedVector3d(point) - origin;
                var height = relative.Dot(axis).TightDivide(axisLength);
                if (!(height.Magnitude <= tolerance))
                    return false;
                var radial = relative.Cross(axis).ScaledLength().TightDivide(axisLength);
                if (!radial.IsFinite)
                    return false;
                var alignment = radius.TightAdd(height.TightMultiply(slope)).TightMultiply(slope);
                if (alignment.Low > 0)
                    positive = new(Math.Max(positive.Low, radial.Low), Math.Max(positive.High, radial.High));
                else if (alignment.High < 0)
                    negative = new(Math.Max(negative.Low, radial.Low), Math.Max(negative.High, radial.High));
                else
                    unresolved = Math.Max(unresolved, radial.High);
                return true;
            }
        }

        private static Frame3d ReadAxialFrame(JsonElement geometry, string originField, string referenceField = "ref_direction")
        {
            var origin = Read(ReadCoordinate(geometry, originField));
            var normal = ReadDirection(geometry, "axis");
            var x = ReadDirection(geometry, referenceField);
            if (Math.Abs(x.Dot(normal)) > FrameTolerance ||
                !Frame3d.TryReadOrthonormalAxes(origin, x, normal.Cross(x), out var frame))
                throw new JsonException("The CADIR analytic carrier frame is not orthogonal.");
            return frame;
        }

        private static SurfaceSplineForm? FormAnalyticSurface(ISurface3d surface, Bounds2d bounds, double tolerance, bool wound)
        {
            IBrepFaceLabel? label = surface switch
            {
                CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
                ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
                SphereSurface3d sphere => new SphereFaceLabel(sphere.Frame, sphere.Radius),
                TorusSurface3d torus => new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
                PlacedRevolutionSurface3d revolved => new RevolutionFaceLabel(revolved),
                _ => null,
            };
            if (label is null)
                return null;
            // The last turn can extend just beyond a quarter line. Keep that part of the modeled domain.
            return wound ? SurfaceSplineForm.CreateWound(label, bounds, tolerance: 0) : SurfaceSplineForm.Create(label, bounds, tolerance);
        }
    }
}
