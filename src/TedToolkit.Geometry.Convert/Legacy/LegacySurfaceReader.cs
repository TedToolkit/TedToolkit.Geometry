// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface database dispatch and the native B-spline and plane readers.

using System.Buffers.Text;
using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

/// <summary>Reads surfaces embedded in legacy SolidCore geometry databases.</summary>
public static partial class LegacySurfaceReader
{
    private const long SurfaceInVolumeType = 15218;
    private const long AffineTransformVolumeType = 22008;
    private const long BendVolumeType = 22006;
    private const long TwistVolumeType = 22011;
    private const long UnbendVolumeType = 22010;

    /// <summary>Reads one surface starting at its object type header.</summary>
    /// <param name="data">The bytes beginning at the surface header.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The text or binary representation of the record.</param>
    /// <returns>The surface, its original natural UV domain, and the bytes consumed.</returns>
    /// <remarks>Supports planes, extrusions, revolutions, curve-bounded surfaces, tensor-product splines, power-basis surfaces,
    /// procedural blends, and offset and STEP wrappers over supported bases.
    /// ASCII supports a clamped spline embedded in an affine transform, a chain of affine transforms,
    /// or a single bend, twist, or unbend volume. Each supported volume may have a simple affine orientation. Unclamped splines
    /// retain the full knot range and continue the boundary spans outside their active domain.
    /// A standalone ASCII volume surface can also store an analytic plane with one plain affine map.
    /// A standalone ASCII spline-based volume surface can store a bend followed by one affine map, or two bends
    /// followed by a terminal twist. Each map in those chains can have a simple affine orientation.
    /// A standalone binary volume surface supports a full clamped polynomial chart and up to two sequential
    /// affine maps. Each can have a simple affine orientation.</remarks>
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
            CurveBoundedSurfaceType => ReadBoundedSurface(ref reader, version, depth),
            OffsetSurfaceType => ReadOffset(ref reader, version, depth),
            StepSurfaceType => ReadStepSurface(ref reader, version, depth),
            SurfaceInVolumeType => ReadSurfaceInVolume(ref reader, version, depth, allowStandaloneVolumeSurface),
            _ => throw new NotSupportedException($"Legacy database surface type {type} is unsupported."),
        };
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
        var readsPlane = reader.IsAscii && allowStandaloneVolumeSurface && type == PlaneType;
        if (!readsPlane && type != SplineSurfaceType)
            throw new NotSupportedException("A legacy volume surface requires a spline base.");
        var (basis, domain) = readsPlane ? ReadPlane(ref reader, version) : ReadSpline(ref reader, version);
        if (!readsPlane && basis is not BSplineSurface)
            throw new NotSupportedException("A legacy volume surface requires a clamped Cartesian spline base.");
        if (!reader.IsAscii && basis is BSplineSurface spline && !spline.Weights.IsEmpty)
            throw new NotSupportedException("A binary legacy volume surface requires a polynomial spline base.");

        var inParameters = reader.IsAscii ? ReadVolumeFlag(ref reader) : ReadMixedVolumeFlag(ref reader);
        var inputSpace = inParameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model;
        reader.SkipLine(); // Volume label in ASCII only.
        if (basis is LegacyPlanarSurface plane)
            return (ReadStandalonePlaneVolume(ref reader, plane, domain, inputSpace), domain);

        var volume = ReadVolumeMap(ref reader, inputSpace, depth + 1, allowDeformation: reader.IsAscii,
            allowNext: true, allowBendNext: reader.IsAscii && allowStandaloneVolumeSurface);
        return (new SurfaceInVolume3d(basis, domain, volume, inputSpace), domain);
    }

    private static SurfaceInVolume3d ReadStandalonePlaneVolume(ref LegacyDatabaseReader reader, LegacyPlanarSurface held,
        Bounds2d domain, VolumeInputSpace inputSpace)
    {
        if (held.StoredSpline is not BSplineSurface cache || !LegacySurfaceEvaluation.HasClampedDomain(cache) ||
            !domain.IsContainedBy(held.AnalyticDomain) || reader.ReadObjectType() != AffineTransformVolumeType)
            throw new NotSupportedException("A legacy plane in a volume requires one affine map and an unclipped analytic chart.");
        var affine = new AffineVolume(ReadAffineVolumeTransformRows(ref reader));
        if (ReadVolumeFlag(ref reader) || ReadVolumeFlag(ref reader))
            throw new NotSupportedException("A legacy plane in a volume does not support NextMap or OrientMap.");

        // SrfInVolume evaluates the analytic plane. Its cached spline supplies only the outer UV domain.
        var plane = new PlanarSurface3d(held.Frame.Origin, held.Frame.XAxis.Scale(held.Scales.X),
            held.Frame.YAxis.Scale(held.Scales.Y));
        return SurfaceInVolume3d.CreateStoredPlane(plane, domain, affine, inputSpace);
    }

    private static bool ReadMixedVolumeFlag(ref LegacyDatabaseReader reader)
    {
        // SrfInVolume writes this line as text even when the surrounding fields are binary.
        var line = reader.ReadRequiredAsciiLine();
        while (!line.IsEmpty && line[0] is (byte)' ' or >= 9 and <= 13)
            line = line[1..];
        if (!Utf8Parser.TryParse(line, out int value, out var consumed))
            throw reader.Invalid("The binary volume surface is missing its textual input-space flag.");
        foreach (var suffix in line[consumed..])
            if (suffix is not (>= 0x20 and <= 0x7e or 9 or 11 or 12 or 13))
                throw reader.Invalid("The binary volume surface has non-ASCII bytes in its textual input-space flag.");
        return value != 0;
    }

    private static VolumeMap3d ReadVolumeMap(ref LegacyDatabaseReader reader, VolumeInputSpace inputSpace, int depth,
        bool allowDeformation, bool allowNext, bool allowBendNext = false)
    {
        if (depth >= MaximumNesting)
            throw reader.Invalid("The volume map nesting limit was exceeded.");

        var type = reader.ReadObjectType();
        VolumeMap3d volume = type switch
        {
            AffineTransformVolumeType => new AffineVolume(ReadAffineVolumeTransformRows(ref reader)),
            BendVolumeType when allowDeformation => ReadBendVolume(ref reader),
            TwistVolumeType when allowDeformation => ReadTwistVolume(ref reader),
            UnbendVolumeType when allowDeformation => ReadUnbendVolume(ref reader),
            _ => throw new NotSupportedException($"Legacy volume map type {type} is unsupported here."),
        };
        // The next map is serialized before the orientation, but consumes this map's model-space output.
        var hasNext = ReadVolumeFlag(ref reader);
        if (hasNext && !allowNext)
            throw new NotSupportedException(reader.IsAscii
                ? "A legacy bend volume supports only one succeeding affine map."
                : "A binary legacy affine volume can contain up to two sequential maps.");
        if (hasNext && type == BendVolumeType && !allowBendNext)
            throw new NotSupportedException("A legacy bend volume with a chained map is unsupported.");
        if (hasNext && type == TwistVolumeType)
            throw new NotSupportedException("A legacy twist volume with a chained map is unsupported.");
        if (hasNext && type == UnbendVolumeType)
            throw new NotSupportedException("A legacy unbend volume with a chained map is unsupported.");
        VolumeMap3d? next = null;
        if (hasNext)
            next = type == BendVolumeType
                ? ReadBendSuccessor(ref reader, depth + 1)
                : ReadVolumeMap(ref reader, VolumeInputSpace.Model, depth + 1, allowDeformation: false,
                    allowNext: reader.IsAscii);

        var oriented = ReadVolumeOrientation(ref reader, volume, inputSpace);
        return next is null ? oriented : oriented.Then(next);
    }

    private static VolumeMap3d ReadBendSuccessor(ref LegacyDatabaseReader reader, int depth)
    {
        var header = reader;
        if (header.ReadObjectType() != BendVolumeType)
            return ReadVolumeMap(ref reader, VolumeInputSpace.Model, depth, allowDeformation: false, allowNext: false);

        if (depth >= MaximumNesting - 1)
            throw reader.Invalid("The volume map nesting limit was exceeded.");
        _ = reader.ReadObjectType();
        var bend = ReadBendVolume(ref reader);
        if (!ReadVolumeFlag(ref reader) || reader.ReadObjectType() != TwistVolumeType)
            throw new NotSupportedException("A second legacy bend in a volume surface requires a terminal twist.");

        var twist = ReadTwistVolume(ref reader);
        if (ReadVolumeFlag(ref reader))
            throw new NotSupportedException("The terminal twist of a legacy bend chain cannot have a successor.");

        // The deeper orientation is stored first. Both successors consume model-space input.
        var orientedTwist = ReadVolumeOrientation(ref reader, twist, VolumeInputSpace.Model);
        var orientedBend = ReadVolumeOrientation(ref reader, bend, VolumeInputSpace.Model);
        return orientedBend.Then(orientedTwist);
    }

    private static VolumeMap3d ReadVolumeOrientation(ref LegacyDatabaseReader reader, VolumeMap3d volume,
        VolumeInputSpace inputSpace)
    {
        if (!ReadVolumeFlag(ref reader))
            return volume;
        if (reader.ReadObjectType() != AffineTransformVolumeType)
            throw new NotSupportedException("A legacy volume surface requires an affine orientation map.");
        var orientation = ReadAffineVolumeTransformRows(ref reader);
        if (ReadVolumeFlag(ref reader) || ReadVolumeFlag(ref reader))
            throw new NotSupportedException("A legacy volume surface requires a simple orientation map.");

        // Parameters pass through the volume and then its orientation. Model-space input starts with the inverse.
        var oriented = volume.Then(new AffineVolume(orientation));
        if (inputSpace == VolumeInputSpace.Parameters)
            return oriented;
        // Native RefreshInvOrientMap keeps its copy of the map if inversion fails.
        var inputMap = orientation.TryInvert(out var inverse) ? inverse : orientation;
        return new AffineVolume(inputMap).Then(oriented);
    }

    private static BendVolume ReadBendVolume(ref LegacyDatabaseReader reader)
    {
        var neutralRadius = reader.ReadDouble();
        reader.SkipLine();
        var singularityTolerance = reader.ReadDouble();
        reader.SkipLine();
        return new BendVolume(Frame3d.Identity, neutralRadius, singularityTolerance);
    }

    private static TwistVolume ReadTwistVolume(ref LegacyDatabaseReader reader)
    {
        var periodDistance = reader.ReadDouble();
        reader.SkipLine();
        var minimumPeriodDistance = reader.ReadDouble();
        reader.SkipLine();
        return new TwistVolume(Frame3d.Identity, periodDistance, minimumPeriodDistance);
    }

    private static UnbendVolume ReadUnbendVolume(ref LegacyDatabaseReader reader)
    {
        var neutralRadius = reader.ReadDouble();
        reader.SkipLine();
        var singularityTolerance = reader.ReadDouble();
        reader.SkipLine();
        return new UnbendVolume(Frame3d.Identity, neutralRadius, singularityTolerance);
    }

    private static Transform3d ReadAffineVolumeTransformRows(ref LegacyDatabaseReader reader)
    {
        Span<double> matrix = stackalloc double[16];
        for (var row = 0; row < matrix.Length; row += 4)
        {
            for (var column = 0; column < 4; column++)
                matrix[row + column] = reader.ReadDouble();
            reader.SkipLine();
        }
        if (matrix[3] != 0 || matrix[7] != 0 || matrix[11] != 0 || matrix[15] != 1)
            throw new NotSupportedException("A legacy affine volume surface has non-affine homogeneous coefficients.");
        return Transform3d.FromRowVectorMatrix(matrix);
    }

    private static bool ReadVolumeFlag(ref LegacyDatabaseReader reader)
    {
        var flag = reader.ReadFlag();
        reader.SkipLine();
        return flag;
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
        var (spline, bounds) = ReadSpline(ref reader, version);
        return (new LegacyPlanarSurface(frame, scales, domain, spline), bounds);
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
        var generator = LegacyCurveReader.ReadGenerator(ref reader, version, depth + 1);
        var (spline, domain) = ReadSpline(ref reader, version, out var form, out var knotType);
        return (new LegacyExtrusionSurface(origin, translation, analyticDomain, generator, swap,
            (ExtrusionGeneratorOrientation)orientation, generatorPoint, generatorDirection, spline, domain, (long)form, (long)knotType), domain);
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
