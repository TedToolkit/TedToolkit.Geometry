// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface database dispatch and the native B-spline and plane readers.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;
using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

/// <summary>Reads surfaces embedded in legacy SolidCore geometry databases.</summary>
public static partial class LegacySurfaceReader
{
    private const long SurfaceInVolumeType = 15218;
    private static readonly ConditionalWeakTable<SurfaceInVolume3d, LegacyPlanarSurface> StoredVolumePlanes = new();

    internal static bool TryGetStoredVolumePlane(SurfaceInVolume3d surface, [NotNullWhen(true)] out LegacyPlanarSurface? plane) =>
        StoredVolumePlanes.TryGetValue(surface, out plane);

    /// <summary>Reads one surface starting at its object type header.</summary>
    /// <param name="data">The bytes beginning at the surface header.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The text or binary representation of the record.</param>
    /// <returns>The surface, its original natural UV domain, and the bytes consumed.</returns>
    /// <remarks>Supports planes, extrusions, revolutions, curve-bounded surfaces, tensor-product splines, power-basis surfaces,
    /// procedural blends, certified ball patches, and offset and STEP wrappers over supported bases.
    /// ASCII supports a clamped spline embedded in an affine transform, a chain of affine transforms,
    /// or a single bend, twist, or unbend volume. Each supported volume may have a simple affine orientation. Unclamped splines
    /// retain the full knot range and continue the boundary spans outside their active domain.
    /// A standalone volume surface can store a clamped Cartesian spline or analytic plane with a sequence of the supported
    /// affine, bend, twist, and unbend maps. Each map can have a simple affine orientation.
    /// Binary volume surfaces use a textual input-space flag.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="InvalidDataException">The record is truncated, malformed, or contains invalid geometry.</exception>
    /// <exception cref="NotSupportedException">The record has an unsupported surface type.</exception>
    public static (ISurface3d Surface, Bounds2d Domain, int BytesRead) Read(ReadOnlySpan<byte> data, ulong version,
        LegacyDatabaseEncoding encoding)
    {
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        var reader = new LegacyDatabaseReader(data, encoding);
        try
        {
            var (surface, domain) = ReadSurface(ref reader, version, depth: 0, allowStandaloneVolumeSurface: true);
            return (surface, domain, reader.Position);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            throw new InvalidDataException($"Legacy surface geometry is invalid at byte {reader.Position}.", error);
        }
    }

    internal static (ISurface3d Surface, Bounds2d Domain) ReadSurface(ref LegacyDatabaseReader reader, ulong version, int depth) =>
        ReadSurface(ref reader, version, depth, allowStandaloneVolumeSurface: false);

    private static (ISurface3d Surface, Bounds2d Domain) ReadSurface(ref LegacyDatabaseReader reader, ulong version, int depth,
        bool allowStandaloneVolumeSurface)
    {
        if (depth >= MaximumNesting)
            throw reader.Invalid("The geometry nesting limit was exceeded.");
        var type = reader.ReadObjectType();
        return type switch
        {
            SplineSurfaceType => ReadSpline(ref reader, version),
            PlaneType => ReadPlane(ref reader, version),
            ConeType or CylinderType or SphereType or TorusType or RevolutionSurfaceType =>
                ReadRevolution(ref reader, type, version, depth),
            ExtrusionSurfaceType => ReadExtrusion(ref reader, version, depth),
            ProceduralBlendType => ReadProceduralBlend(ref reader, version, depth),
            BallPatchType => ReadBallPatch(ref reader, version),
            CurveBoundedSurfaceType => ReadBoundedSurface(ref reader, version, depth),
            OffsetSurfaceType => ReadOffset(ref reader, version, depth),
            StepSurfaceType => ReadStepSurface(ref reader, version, depth),
            SurfaceInVolumeType => ReadSurfaceInVolume(ref reader, version, depth, allowStandaloneVolumeSurface),
            _ => throw new NotSupportedException($"Legacy database surface type {type} is unsupported."),
        };
    }

    private static (ISurface3d Surface, Bounds2d Domain) ReadBallPatch(ref LegacyDatabaseReader reader, ulong version)
    {
        // The sphere definition precedes the spline body, without a second object header.
        var center = new Point3d(reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble());
        var radius = reader.ReadDouble();
        reader.SkipLine();
        if (!center.IsFinite || !(radius > 0 && double.IsFinite(radius)))
            throw reader.Invalid("A ball patch requires a finite center and positive radius.");
        var (surface, domain) = ReadSpline(ref reader, version);
        if (surface is not BSplineSurface spline || !BallPatchSurface3d.TryCreate(spline, new(center, radius), out var patch))
            throw reader.Invalid("The ball patch requires a clamped rational spline on its declared sphere.");
        return (patch, domain);
    }

    internal static ISurface3d ReadBrepSurface(ref LegacyDatabaseReader reader, ulong version)
    {
        if (version > 32)
            return ReadSurface(ref reader, version, 0).Surface;

        var type = reader.ReadObjectType();
        if (type == SplineSurfaceType)
            return ReadSpline(ref reader, version).Surface;
        if (type != OffsetSurfaceType)
            throw new NotSupportedException($"Legacy B-rep version {version} cannot contain surface type {type}.");

        var distance = reader.ReadDouble();
        reader.SkipLine();
        var (basis, domain) = ReadSpline(ref reader, version);
        var spline = basis is LegacyUnclampedSurface stored ? stored.Spline : basis;
        return new LegacyOffsetSurface(basis, domain, distance, allowExtension: false,
            periodicU: spline is BSplineSurface u && u.IsPeriodic(SurfaceParameterAxis.U),
            periodicV: spline is BSplineSurface v && v.IsPeriodic(SurfaceParameterAxis.V),
            extendedBasis: null, extendedDomain: default);
    }

    // Follows SrfInVolume::read_from_db and its mixed ASCII and binary layout.
    private static (ISurface3d, Bounds2d) ReadSurfaceInVolume(ref LegacyDatabaseReader reader, ulong version, int depth,
        bool allowStandaloneVolumeSurface)
    {
        if (!reader.IsAscii && !allowStandaloneVolumeSurface)
            throw new NotSupportedException("A binary legacy surface in a volume requires the standalone surface reader.");

        reader.SkipLine(); // Base surface label.
        var type = reader.ReadObjectType();
        var readsPlane = allowStandaloneVolumeSurface && type == PlaneType;
        if (!readsPlane && type != SplineSurfaceType)
            throw new NotSupportedException("A legacy volume surface requires a spline base.");
        var (basis, domain) = readsPlane ? ReadPlane(ref reader, version) : ReadSpline(ref reader, version);
        if (!readsPlane && basis is not BSplineSurface)
            throw new NotSupportedException("A legacy volume surface requires a clamped Cartesian spline base.");

        var inParameters = reader.IsAscii ? reader.ReadFlag() : LegacyVolumeMapReader.ReadMixedInputFlag(ref reader);
        if (reader.IsAscii)
            reader.SkipLine();
        var inputSpace = inParameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model;
        reader.SkipLine(); // Volume label in ASCII only.
        var volume = LegacyVolumeMapReader.Read(ref reader, inputSpace, depth + 1, allowDeformation: true,
            allowNext: true, allowDeformationChain: allowStandaloneVolumeSurface);
        if (basis is not LegacyPlanarSurface held)
            return (new SurfaceInVolume3d(basis, domain, volume, inputSpace), domain);

        if (held.StoredSpline is not BSplineSurface cache || !LegacySurfaceEvaluation.HasClampedDomain(cache) ||
            !domain.IsContainedBy(held.AnalyticDomain))
            throw new NotSupportedException("A legacy plane in a volume requires an unclipped analytic chart.");
        // SrfInVolume evaluates the analytic plane. Its cached spline supplies only the outer UV domain.
        var plane = new PlanarSurface3d(held.Frame.Origin, held.Frame.XAxis.Scale(held.Scales.X),
            held.Frame.YAxis.Scale(held.Scales.Y));
        var embedded = SurfaceInVolume3d.CreateStoredPlane(plane, domain, volume, inputSpace);
        StoredVolumePlanes.Add(embedded, held);
        return (embedded, domain);
    }

    private static (ISurface3d, Bounds2d) ReadOffset(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var distance = reader.ReadDouble();
        reader.SkipLine();
        var allowExtension = reader.ReadFlag();
        reader.SkipLine();
        var periodicU = reader.ReadFlag();
        reader.SkipLine();
        var periodicV = reader.ReadFlag();
        reader.SkipLine();
        var hasExtension = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine(); // The base label in the ASCII record.
        var (basis, basisDomain) = ReadSurface(ref reader, version, depth + 1);
        reader.SkipLine(); // A label indicating whether a second record follows.
        (ISurface3d? extended, Bounds2d extendedDomain) =
            hasExtension ? ReadSurface(ref reader, version, depth + 1) : (null, default);
        var offset = new LegacyOffsetSurface(basis, basisDomain, distance, allowExtension, periodicU, periodicV,
            extended, extendedDomain);
        return (offset, offset.Domain);
    }

    private static (ISurface3d, Bounds2d) ReadStepSurface(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        reader.SkipLine(); // The base label in the ASCII record.
        var (basis, domain) = ReadSurface(ref reader, version, depth + 1);
        var step = new LegacyStepSurface(basis, domain);
        return (step, step.Domain);
    }

    private static (ISurface3d Surface, Bounds2d Domain) ReadSpline(ref LegacyDatabaseReader reader, ulong version) =>
        ReadSpline(ref reader, version, out _, out _);

    private static (ISurface3d Surface, Bounds2d Domain) ReadSpline(ref LegacyDatabaseReader reader, ulong version,
        out ulong form, out ulong knotType)
    {
        var lastU = reader.ReadInt64();
        var lastV = reader.ReadInt64();
        reader.SkipLine();
        var degreeU = reader.ReadInt16();
        var degreeV = reader.ReadInt16();
        reader.SkipLine();
        var flag = reader.ReadInt16();
        reader.SkipLine();
        knotType = 1;
        form = 9;
        if (version > 32)
        {
            knotType = reader.ReadUInt64();
            reader.SkipLine();
            form = reader.ReadUInt64();
            reader.SkipLine();
            if (knotType > 4 || form > 11)
                throw reader.Invalid("The surface knot type or form is outside its enumeration.");
        }
        if (degreeU is < 1 or > MaximumSplineDegree || degreeV is < 1 or > MaximumSplineDegree ||
            lastU < degreeU || lastV < degreeV || lastU >= Array.MaxLength - degreeU - 2 ||
            lastV >= Array.MaxLength - degreeV - 2 || flag is not (0 or 1))
            throw reader.Invalid("The spline surface dimensions, degrees, or rational flag are invalid.");
        var count = (lastU + 1) * (lastV + 1);
        if (count > Array.MaxLength)
            throw reader.Invalid("The declared surface control net is too large.");
        var countU = (int)lastU + degreeU + 2;
        var countV = (int)lastV + degreeV + 2;
        var rational = flag == 1;
        reader.EnsureAvailable((ulong)count * (ulong)(3 + flag) + (ulong)countU + (ulong)countV, reader.IsAscii ? 1 : 8);
        if (form == PowerBasisSurfaceForm)
            return ReadPowerBasis(ref reader, (int)lastU, (int)lastV, degreeU, degreeV, rational, knotType);
        return rational
            ? ReadRational(ref reader, (int)count, degreeU, degreeV, countU, countV)
            : ReadPolynomial(ref reader, (int)count, degreeU, degreeV, countU, countV);
    }

    private static (ISurface3d, Bounds2d) ReadPowerBasis(ref LegacyDatabaseReader reader, int lastU, int lastV,
        int degreeU, int degreeV, bool rational, ulong knotType)
    {
        var count = (lastU + 1) * (lastV + 1);
        PowerBasisSurface3d polynomial;
        if (rational)
        {
            var coefficients = new HomogeneousPoint3d[count];
            for (var i = 0; i < count; i++)
            {
                var numerator = new Vector3d(reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble());
                var weight = reader.ReadDouble();
                reader.SkipLine();
                if (weight == -double.MaxValue)
                    throw reader.Invalid("A denominator coefficient uses the reserved no-weight marker.");
                coefficients[i] = new(numerator, weight);
            }
            polynomial = new(lastU, lastV, coefficients);
        }
        else
        {
            var coefficients = new Vector3d[count];
            for (var i = 0; i < count; i++)
                coefficients[i] = reader.ReadVector();
            polynomial = new(lastU, lastV, coefficients);
        }
        var u = reader.ReadKnots(lastU + degreeU + 2);
        var v = reader.ReadKnots(lastV + degreeV + 2);
        var bounds = new Bounds2d(u[0], v[0], u[^1], v[^1]);
        if (!bounds.IsValid)
            throw reader.Invalid("The power-basis record's stored range is invalid.");
        return (new LegacyPowerBasisSurface(polynomial, degreeU, degreeV, u, v, knotType), bounds);
    }

    private static (ISurface3d, Bounds2d) ReadPolynomial(ref LegacyDatabaseReader reader, int count, int degreeU, int degreeV,
        int countU, int countV)
    {
        var points = new Point3d[count];
        for (var i = 0; i < points.Length; i++)
            points[i] = reader.ReadVector().AsPoint();
        var u = reader.ReadKnots(countU);
        var v = reader.ReadKnots(countV);
        if (!HasBreak(u, degreeU) && !HasBreak(v, degreeV))
            return WithKnotDomain(BSplineSurface.CreateUnclamped(degreeU, degreeV, points, u, v), degreeU, degreeV, u, v);
        var controls = Array.ConvertAll(points, point => new HomogeneousPoint3d(point.OffsetFrom(default), 1));
        return WithKnotDomain(new HomogeneousBSplineSurface(degreeU, degreeV, controls, u, v), degreeU, degreeV, u, v);
    }

    private static (ISurface3d, Bounds2d) ReadRational(ref LegacyDatabaseReader reader, int count, int degreeU, int degreeV,
        int countU, int countV)
    {
        var controls = new HomogeneousPoint3d[count];
        var allPositive = true;
        for (var i = 0; i < controls.Length; i++)
        {
            var numerator = new Vector3d(reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble());
            var weight = reader.ReadDouble();
            reader.SkipLine();
            if (weight == -double.MaxValue)
                weight = 1;
            allPositive &= weight > 0;
            controls[i] = new(numerator, weight);
        }
        var u = reader.ReadKnots(countU);
        var v = reader.ReadKnots(countV);
        if (allPositive && !HasBreak(u, degreeU) && !HasBreak(v, degreeV))
        {
            var points = new Point3d[count];
            var weights = new double[count];
            for (var i = 0; i < points.Length; i++)
            {
                if (!controls[i].TryGetCartesianPoint(out points[i]))
                    return WithKnotDomain(new HomogeneousBSplineSurface(degreeU, degreeV, controls, u, v), degreeU, degreeV, u, v);
                weights[i] = controls[i].Weight;
            }
            return WithKnotDomain(BSplineSurface.CreateUnclamped(degreeU, degreeV, points, u, v, weights), degreeU, degreeV, u, v);
        }
        return WithKnotDomain(new HomogeneousBSplineSurface(degreeU, degreeV, controls, u, v), degreeU, degreeV, u, v);
    }

    private static (ISurface3d, Bounds2d) ReadPlane(ref LegacyDatabaseReader reader, ulong version)
    {
        var origin = reader.ReadVector().AsPoint();
        var x = reader.ReadVector();
        var y = reader.ReadVector();
        var domain = reader.ReadDomain();
        var scales = new Vector2d(reader.ReadDouble(), reader.ReadDouble());
        reader.SkipLine();
        if (!Frame3d.TryCreate(origin, x, y, out var frame))
            throw reader.Invalid("The plane placement does not define finite axes.");
        var (spline, bounds) = ReadSpline(ref reader, version, out var form, out var knotType);
        return (new LegacyPlanarSurface(frame, scales, domain, spline, (long)form, (long)knotType), bounds);
    }

    private static (ISurface3d, Bounds2d) ReadExtrusion(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var origin = reader.ReadVector().AsPoint();
        var translation = reader.ReadVector();
        var analyticDomain = reader.ReadBounds();
        var orientation = reader.ReadUInt64();
        reader.SkipLine();
        if (orientation > (ulong)ExtrusionGeneratorOrientation.Undefined)
            throw reader.Invalid("The extrusion generator orientation is invalid.");
        var swap = reader.ReadFlag();
        reader.SkipLine();
        var generatorPoint = reader.ReadVector().AsPoint();
        var generatorDirection = reader.ReadVector();
        reader.SkipLine(); // The generator label in the ASCII record.
        var generator = LegacyCurveReader.ReadGenerator(ref reader, version, depth + 1, out var generatorSplineMetadata);
        var (spline, domain) = ReadSpline(ref reader, version, out var form, out var knotType);
        return (new LegacyExtrusionSurface(origin, translation, analyticDomain, generator, swap,
            (ExtrusionGeneratorOrientation)orientation, generatorPoint, generatorDirection, spline, domain, (long)form, (long)knotType,
            generatorSplineMetadata), domain);
    }

    private static (ISurface3d, Bounds2d) ReadBoundedSurface(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var spatialCount = reader.ReadUInt64();
        reader.SkipLine();
        var uvCount = reader.ReadUInt64();
        reader.SkipLine();
        var implicitOuter = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine(); // The basis label in the ASCII record.
        var (basis, domain) = ReadSurface(ref reader, version, depth + 1);
        if (spatialCount > (ulong)Array.MaxLength || uvCount > (ulong)Array.MaxLength)
            throw reader.Invalid("A boundary count exceeds the supported array size.");
        reader.EnsureAvailable(spatialCount + uvCount, reader.IsAscii ? 1 : 2 * sizeof(long));
        var spatial = new ICurve3d[(int)spatialCount];
        var parameters = new ICurve2d[(int)uvCount];
        for (var i = 0; i < spatial.Length; i++)
            spatial[i] = LegacyCurveReader.ReadCurve(ref reader, version, depth + 1);
        for (var i = 0; i < parameters.Length; i++)
        {
            var curve = LegacyCurveReader.ReadCurve(ref reader, version, depth + 1, out var dimension);
            parameters[i] = new LegacyParameterBoundary(curve, dimension);
        }
        return (new CurveBoundedSurface3d(basis, spatial, parameters, implicitOuter), domain);
    }

    internal static BSplineSurface RequireCartesianSpline(ISurface3d surface) => surface switch
    {
        BSplineSurface spline => spline,
        _ => throw new NotSupportedException("The curve association requires a clamped Cartesian spline support."),
    };

    private static (ISurface3d Surface, Bounds2d Domain) WithKnotDomain(ISurface3d spline, int degreeU, int degreeV,
        double[] u, double[] v)
    {
        var natural = new Bounds2d(u[0], v[0], u[^1], v[^1]);
        var active = new Bounds2d(u[degreeU], v[degreeV], u[^(degreeU + 1)], v[^(degreeV + 1)]);
        return (natural == active ? spline : new LegacyUnclampedSurface(spline, active, natural), natural);
    }

    private static bool HasBreak(ReadOnlySpan<double> knots, int degree)
    {
        var end = knots.Length - degree - 1;
        for (var i = degree + 1; i < end; i++)
            if (knots[i] != knots[degree] && knots[i] != knots[end] && knots[i] == knots[i - degree])
                return true;
        return false;
    }
}
