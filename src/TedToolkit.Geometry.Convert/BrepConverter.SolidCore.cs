using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Imports the geometry tables of a decoded SCBREP05 body.</summary>
    /// <param name="file">The native file with its version-four or version-five geometry.</param>
    /// <returns>The portable B-rep with its native entity indices and authored trims.</returns>
    /// <exception cref="ArgumentNullException">The native file is null.</exception>
    /// <exception cref="InvalidDataException">The native geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">A geometric definition has no managed import.</exception>
    public static BrepRecord FromSolidCoreNative(SolidCoreNativeBrepFile file)
    {
        ArgumentNullException.ThrowIfNull(file);
        return FromSolidCoreRecord(file.Solid);
    }

    /// <summary>Maps a SolidCore geometry record of version four or five to the managed portable B-rep.</summary>
    /// <param name="solid">The native geometry object.</param>
    /// <returns>The portable body, including radial cycles and material and void shells.</returns>
    /// <remarks>The modeled edge and face charts retain the original knot domains and UV trims.
    /// Native body intersection tolerance is converted from the full band to the managed half-width.</remarks>
    /// <exception cref="InvalidDataException">The native geometry, topology, or canonical ordering is invalid.</exception>
    /// <exception cref="NotSupportedException">A geometric definition has no managed import.</exception>
    public static BrepRecord FromSolidCoreRecord(JsonElement solid)
    {
        try
        {
            var record = new SolidCoreGeometryReader().Read(solid, out var nativeRayForms);
            ValidateRecord(record);
            ImmutableArray<FaceRecord>.Builder? faces = null;
            var authoredFaces = solid.GetProperty("faces");
            for (var i = 0; i < record.Faces.Length; i++)
            {
                var face = record.Faces[i];
                if (face.ProceduralBlend is { } blend)
                {
                    var form = SurfaceConverter.ReadSpline(face.Surface!);
                    if (face.ModeledDomain is { } domain)
                    {
                        Bounds2d modeled = new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd);
                        if (modeled != form.ActiveSurfaceBounds)
                            form = form.Extract(modeled);
                    }
                    _ = ProceduralBlendSurface3d.CreateCertified(SurfaceConverter.BuildBlendDefinition(blend.Definition), form,
                        blend.FormDeviationBound, SurfaceConverter.ReadBlendMap(blend.Map), blend.HasSectionContinuation);
                }
                else if (face.SurfaceLabel is ExactRoundSurfaceRecord exact &&
                    !ExactRoundBuilder.CertifyExactRoundForm(ReadExactRound(exact), SurfaceConverter.ReadSpline(face.Surface!)))
                    throw new InvalidDataException("The native exact round does not certify its authored spline form.");
                else if (face.SurfaceLabel is OffsetFaceDefinitionRecord offset &&
                    !SurfaceConverter.ReadOffsetFaceDefinition(offset).CertifyForm(SurfaceConverter.ReadSpline(face.Surface!)))
                    throw new InvalidDataException("The native offset definition does not certify its authored spline form.");
                else if (face.Surface is not null)
                {
                    var native = authoredFaces[i].GetProperty("surface");
                    if (!NativeScrewSweepProvenanceConverter.IsScrew(native))
                    {
                        // SolidCore Face::parameters uses the authored NURBS. Dividing by the weight
                        // for the portable spline can map adjacent numerators to the same coordinate.
                        if (nativeRayForms?.GetValueOrDefault(i) is HomogeneousSplineSurfaceRecord raw)
                        {
                            faces ??= record.Faces.ToBuilder();
                            faces[i] = face with { NativeRationalForm = raw };
                        }
                        continue;
                    }
                    var completed = NativeScrewSweepProvenanceConverter.Complete(face, native);
                    if (!ReferenceEquals(completed, face))
                    {
                        faces ??= record.Faces.ToBuilder();
                        faces[i] = completed;
                        nativeRayForms?.Remove(i);
                    }
                }
            }
            if (faces is not null)
                record = record with { Faces = faces.ToImmutable() };
            RegisterNativeRaySplines(record, nativeRayForms);
            return record;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
        {
            throw new InvalidDataException($"The native B-rep geometry is invalid. {error.Message}", error);
        }
    }
}
