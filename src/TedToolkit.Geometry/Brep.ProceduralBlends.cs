// Adapts certified face adoption in SolidCore's surface/procedural_blend/convert.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Creates a snapshot with a certified procedural blend on an existing face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="definition">The procedural construction in its leader and section parameters.</param>
    /// <param name="formDeviationBound">The positive finite model-space separation to certify.</param>
    /// <param name="parameterMap">The chart map into the construction. Null uses the identity.</param>
    /// <returns>A snapshot with the existing topology, trims and spline form and the certified definition.</returns>
    /// <remarks>The certificate handles chamfers, constant-radius rounds of orders one through four, and circular rounds
    /// with a polynomial or rational radius law with continuous radius and slope. Straight leaders support two planes
    /// or a cylinder paired with a parallel plane or cylinder. Chamfers and rounds on planes or smooth spline
    /// support cells also allow a regular spline leader. Clipped, reversed, and swapped
    /// charts are supported.</remarks>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or bound is invalid.</exception>
    /// <exception cref="ArgumentException">The chart is invalid or the form cannot be certified against the definition.</exception>
    public Brep WithProceduralBlend(BrepFaceId face, ProceduralBlendDefinition3d definition, double formDeviationBound,
        ProceduralBlendParameterMap? parameterMap = null) =>
        WithProceduralBlend(face, definition, formDeviationBound, parameterMap, sectionContinuation: false);

    /// <summary>Creates a snapshot with an existing procedural blend certified against a face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="blend">The definition, bound, and map expressed in the face's parameter chart.</param>
    /// <returns>A snapshot with the procedural evaluator attached to the existing face form and trims.</returns>
    /// <remarks>The certificate includes any continued section past its feet. The modeled face form supplies the
    /// geometry to certify.</remarks>
    /// <exception cref="ArgumentNullException">The blend is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArgumentException">The face's chart or form cannot be certified for the blend.</exception>
    public Brep WithProceduralBlend(BrepFaceId face, ProceduralBlendSurface3d blend)
    {
        ArgumentNullException.ThrowIfNull(blend);
        return WithProceduralBlend(face, blend.Definition, blend.FormDeviationBound, blend.ParameterMap, blend.HasSectionContinuation);
    }

    private Brep WithProceduralBlend(BrepFaceId face, ProceduralBlendDefinition3d definition, double bound,
        ProceduralBlendParameterMap? map, bool sectionContinuation)
    {
        var entity = RequireFaceForQuery(face).WithProceduralBlend(definition, bound, map, sectionContinuation);
        var faces = (BrepFace[])_faces.Clone();
        faces[face.Index] = entity;
        return new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }
}
