namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class AngularSolidReference
{
    internal static async Task Check(IReadOnlyDictionary<string, double[]> native, Frame3d frame)
    {
        const double radiansPerDegree = Math.PI / 180;
        const double sphereRadius = 4;
        var sphericalSweep = 150 * radiansPerDegree;
        var sphere = BrepPrimitives.CreateSphere(frame, sphereRadius, -30, 120);
        await CheckBody(sphere, "sphere-sector", (2 * sphericalSweep + Math.PI) * sphereRadius * sphereRadius,
            2 * sphericalSweep / 3 * sphereRadius * sphereRadius * sphereRadius, poles: 2);
        await CheckCone(BrepPrimitives.CreateCone(frame, 2.5, 1.2, 5, 15, 145), 2.5, 1.2, 5, 130, "frustum-sector");
        await CheckCone(BrepPrimitives.CreateCone(frame, 3, 0, 5, 20, 150), 3, 0, 5, 130, "top-apex-sector");
        await CheckCone(BrepPrimitives.CreateCone(frame, 0, 3, 5, 20, 150), 0, 3, 5, 130, "base-apex-sector");
        await CheckCone(BrepPrimitives.CreateCylinder(frame, 2.75, 4.5, -80, 155), 2.75, 2.75, 4.5, 235, "cylinder-sector");
        await CheckTorus(4, 1.5, 300, 430, "torus-sector");
        await CheckTorus(3, 3, 20, 150, "horn-sector");
        var almostFull = 404.999995;
        var cone = BrepPrimitives.CreateCone(frame, 3, 2, 5, 45, 405);
        var nearCone = BrepPrimitives.CreateCone(frame, 3, 2, 5, 45, almostFull);
        var area = Math.PI * (13 + 5 * double.Hypot(5, 1));
        var volume = Math.PI * 5 * 19 / 3;
        await CheckBody(cone, "full-turn-cone", area, volume);
        await CheckBody(nearCone, "near-full-cone", area, volume);
        await CheckBody(BrepPrimitives.CreateSphere(frame, sphereRadius, 45, almostFull), "near-full-sphere",
            4 * Math.PI * sphereRadius * sphereRadius, 4 * Math.PI / 3 * sphereRadius * sphereRadius * sphereRadius, poles: 2);
        await CheckBody(BrepPrimitives.CreateTorus(frame, 4, 1.5, 45, almostFull), "near-full-torus",
            Math.Tau * Math.Tau * 6, Math.Tau * Math.PI * 9);
        await CheckBody(BrepPrimitives.CreateTorus(frame, 3, 3, 45, almostFull), "near-full-horn",
            Math.Tau * Math.Tau * 9, Math.Tau * Math.PI * 27);
        await CheckBody(BrepPrimitives.CreateTorus(frame, 2, 3, 45, almostFull), "near-full-spindle", null, 0);

        await Assert.That(native["reverse-sphere-sector-status"].SequenceEqual([1007, 0])).IsTrue();
        Action negativeSector = () => _ = BrepPrimitives.CreateSphere(frame, -4, 15, 105);
        await Assert.That(negativeSector).Throws<ArgumentOutOfRangeException>();
        await Assert.That(native["spindle-sector-status"].SequenceEqual([1025, 0])).IsTrue();
        Action spindleSector = () => _ = BrepPrimitives.CreateTorus(frame, 2, 3, 20, 150);
        await Assert.That(spindleSector).Throws<ArgumentOutOfRangeException>();

        async Task CheckCone(Brep body, double lower, double upper, double height, double degrees, string key)
        {
            var halfSweep = .5 * degrees * radiansPerDegree;
            var lateral = halfSweep * (lower + upper) * double.Hypot(height, upper - lower);
            var caps = halfSweep * (lower * lower + upper * upper) + height * (lower + upper);
            var volume = halfSweep * height / 3 * (lower * lower + lower * upper + upper * upper);
            await CheckBody(body, key, lateral + caps, volume, lower == 0 || upper == 0 ? 1 : 0);
        }

        async Task CheckTorus(double major, double minor, double start, double end, string key)
        {
            var sweep = (end - start) * radiansPerDegree;
            var body = BrepPrimitives.CreateTorus(frame, major, minor, start, end);
            await CheckBody(body, key, Math.Tau * minor * (major * sweep + minor),
                Math.PI * minor * minor * major * sweep);
        }

        async Task CheckBody(Brep body, string key, double? area, double volume, int poles = 0)
        {
            await Assert.That(native[key + "-status"].SequenceEqual([1000, 1])).IsTrue().Because(key);
            await SolidBrepReference.CheckTopology(body, native, key, (face, trace, label) =>
                face.Surface.DegreeU == 1 && face.Surface.DegreeV == 1
                    ? CheckPlane(face.Surface, trace, label) : PlanarBrepReference.CheckSurface(face.Surface, trace, label));
            await CheckTrimLoops(body, poles, key);
            if (area is { } expectedArea)
                await SolidBrepReference.CheckMass(native[key + "-mass"], expectedArea, volume, key);
        }
    }

    internal static async Task CheckTrimLoops(Brep body, int poles, string key)
    {
        foreach (var shell in body.Shells.ToArray())
        {
            var poleCount = 0;
            foreach (var side in shell.Faces.ToArray())
            {
                var face = body.GetFace(side.Face);
                var loop = face.Loops.ToArray().Single();
                var trims = body.GetLoop(loop).TrimCount;
                for (var i = 0; i < trims; i++)
                {
                    var trim = body.GetLoopTrim(side, loop, i);
                    var next = body.GetLoopTrim(side, loop, (i + 1) % trims);
                    var end = body.EvaluateParameterTrim(trim, 1);
                    var start = body.EvaluateParameterTrim(next, 0);
                    await GeometryAssert.Close(end.X, start.X, $"{key} trim U closure");
                    await GeometryAssert.Close(end.Y, start.Y, $"{key} trim V closure");
                    if (trim.SingularVertex is not { } vertex)
                        continue;
                    poleCount++;
                    foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                    {
                        var uv = body.EvaluateParameterTrim(trim, fraction);
                        await PlanarBrepReference.CheckPoint(face.Surface.Evaluate(uv.X, uv.Y),
                            body.GetVertex(vertex).Point, $"{key} pole");
                    }
                }
            }
            await Assert.That(poleCount).IsEqualTo(poles).Because(key);
        }
    }

    internal static async Task CheckPlane(BSplineSurface surface, double[] native, string key)
    {
        var origin = PlanarBrepReference.ReadPoint(native, 4);
        var u = PlanarBrepReference.ReadPoint(native, 7);
        var v = PlanarBrepReference.ReadPoint(native, 10);
        var hasFrame = Frame3d.TryCreate(origin, new(u.X - origin.X, u.Y - origin.Y, u.Z - origin.Z),
            new(v.X - origin.X, v.Y - origin.Y, v.Z - origin.Z), out var frame);
        await Assert.That(hasFrame).IsTrue().Because(key);
        foreach (var corner in surface.ControlPoints.ToArray())
            await GeometryAssert.Close(frame.ToLocal(corner).Z, 0, $"{key} cap plane");
        var du = frame.ToLocal(surface.EvaluateWithDerivatives(surface.DomainU.Start, surface.DomainV.Start).DerivativeU);
        var dv = frame.ToLocal(surface.EvaluateWithDerivatives(surface.DomainU.Start, surface.DomainV.Start).DerivativeV);
        await Assert.That(du.X * dv.Y - du.Y * dv.X).IsGreaterThan(0).Because($"{key} cap orientation");
    }
}
