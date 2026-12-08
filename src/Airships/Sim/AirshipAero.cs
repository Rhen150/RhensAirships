namespace Airships.Sim;

/// <summary>
/// The minimum of airship aerodynamics that KSA's bounding-box model gets badly wrong: hull drag
/// along and across the envelope, and the tail fins' weathervane stability and control power.
/// Also the lift a hybrid airship flies on: wings, and the hull itself at an angle to the flow.
/// Not modelled: the Munk moment, wind, and stall beyond a clamp.
/// </summary>
public static class AirshipAero
{
    /// <summary>
    /// Drag over volume^(2/3) for a streamlined hull with fins, flying nose first. Real rigid
    /// airships measured 0.02 to 0.03.
    /// </summary>
    public const double VolumetricCd = 0.025;

    /// <summary>
    /// Drag of the gondola and whatever else hangs outside the hull, as a box round it: Cd on its
    /// end faces along the hull (a faired nose and tail, like a streamlined car body), Cd on its
    /// broadside faces (a long flat-sided box), and skin friction on its whole surface (a
    /// turbulent flat plate's 0.003, raised for rivets, windows and seams). KSA's own box puts 0.3
    /// to 1.2 on the faces and 0.1 on the skin, which for a 90 m gondola was ten times the hull.
    /// </summary>
    public const double GondolaEndCd = 0.4, GondolaSideCd = 1.1, SkinFrictionCd = 0.005;

    /// <summary>
    /// The outside-of-hull box's drag area along one body axis, m2: its end faces where the axis
    /// runs along the hull, its broadside where it runs across, blended by the axis's share along
    /// the hull, plus skin friction on the whole box.
    /// </summary>
    /// <param name="alongHull">|cos| of the angle between this body axis and the hull's axis.</param>
    public static double BoxCdA(double faceM2, double alongHull, double surfaceM2) =>
        faceM2 * (GondolaEndCd * alongHull + GondolaSideCd * (1.0 - alongHull)) + SkinFrictionCd * surfaceM2;

    /// <summary>Side area of the authored hull over L*D.</summary>
    public const double SideAreaFill = 0.75;

    /// <summary>
    /// Area of one tail fin at scale 1 outside the hull, control surface included, m2: the owner's
    /// swept fin (blender/source/EnvelopeFins.blend) measures 2.39 m2 clear of the hull, its
    /// control surface 0.60 m by 1.78 m.
    /// </summary>
    public const double FinAreaAtScale1 = 3.46;

    /// <summary>Fin lift slope per radian, for a low aspect ratio fin behind a hull.</summary>
    public const double FinLiftSlope = 2.5;

    /// <summary>Lift slope per radian of control deflection, rudder or elevator.</summary>
    public const double ControlLiftSlope = 1.5;

    public const double MaxControlDeflectionRad = 25.0 * Math.PI / 180.0;

    /// <summary>Fins stall: the restoring moment stops growing past this angle.</summary>
    public const double FinStallRad = 20.0 * Math.PI / 180.0;

    /// <summary>Fin centre of pressure behind the hull's middle, as a share of its length.</summary>
    public const double FinArmShare = 0.42;

    /// <summary>Drag area nose first, m2.</summary>
    public static double AxialCdA(double volumeM3) => VolumetricCd * Math.Pow(volumeM3, 2.0 / 3.0);

    /// <summary>Drag area broadside on, m2.</summary>
    public static double CrossCdA(double lengthM, double diameterM) =>
        EnvelopeMath.CrossflowCd * SideAreaFill * lengthM * diameterM;

    /// <summary>
    /// Drag area for airflow along a direction that makes <paramref name="cosToAxis"/> with the
    /// hull's axis, blending the two by cos^2 the way a slender body's crossflow does.
    /// </summary>
    public static double CdAAlong(double cosToAxis, double axialCdA, double crossCdA)
    {
        double c2 = cosToAxis * cosToAxis;
        return axialCdA * c2 + crossCdA * (1.0 - c2);
    }

    /// <summary>Area of one pair of fins (two vertical, or two horizontal), m2.</summary>
    public static double FinPairAreaM2(double scaleX, double scaleD) => 2.0 * FinAreaAtScale1 * scaleX * scaleD;

    public static double FinArmM(double lengthM) => FinArmShare * lengthM;

    /// <summary>
    /// How far out from the hull's axis a fin's lift acts, m at scale 1: the area-weighted centroid
    /// of the exposed fin (1.78 m out) and the control surface (0.64 to 2.42 m, so 1.53 m).
    /// </summary>
    public const double FinRollArmAtScale1 = 1.70;

    public static double FinRollArmM(double scaleD) => FinRollArmAtScale1 * scaleD;

    /// <summary>
    /// Restoring moment magnitude per unit dynamic pressure for a flow angle off the nose, N*m/Pa:
    /// fin lift times its arm, linear up to stall and flat beyond.
    /// </summary>
    public static double StabilityMomentPerQ(double finPairArea, double armM, double angleRad)
    {
        double a = Math.Clamp(angleRad, -FinStallRad, FinStallRad);
        return finPairArea * FinLiftSlope * a * armM;
    }

    /// <summary>
    /// Roll moment per unit dynamic pressure at full deflection, N*m/Pa: all four surfaces
    /// deflected the same way round the hull, like ailerons, each pushing at the roll arm.
    /// </summary>
    public static double RollMomentPerQ(double finPairArea, double rollArmM) =>
        2.0 * finPairArea * ControlLiftSlope * MaxControlDeflectionRad * rollArmM;

    /// <summary>Control moment per unit dynamic pressure at full deflection, N*m/Pa.</summary>
    public static double ControlMomentPerQ(double finPairArea, double armM) =>
        finPairArea * ControlLiftSlope * MaxControlDeflectionRad * armM;

    /// <summary>
    /// Hull lift slope per radian of angle of attack, on volume^(2/3). Bodies of revolution of
    /// fineness 5 to 7 measure roughly 0.5 to 0.8; this sits mid-range.
    /// </summary>
    public const double HullLiftSlope = 0.6;

    /// <summary>Hull lift reference area, m2.</summary>
    public static double HullLiftArea(double volumeM3) => Math.Pow(volumeM3, 2.0 / 3.0);

    /// <summary>Hull lift coefficient for a flow angle off the axis, rad. Saturates past the fin stall.</summary>
    public static double HullCl(double angleRad) =>
        HullLiftSlope * Math.Clamp(angleRad, -2.0 * FinStallRad, 2.0 * FinStallRad);

    public const double WingClMax = 1.2;

    /// <summary>Profile drag of a thin symmetric section.</summary>
    public const double WingCd0 = 0.012;

    /// <summary>Span efficiency.</summary>
    public const double WingOswald = 0.8;

    /// <summary>
    /// Lift coefficient of a symmetric wing at an angle of attack: linear to CLmax, then falling to
    /// half of it by twice the stall angle and holding there (a flat plate's deep-stall lift).
    /// </summary>
    public static double WingCl(double liftSlope, double alphaRad)
    {
        double slope = liftSlope;
        double stall = WingClMax / slope;
        double a = Math.Abs(alphaRad);
        double cl = a <= stall
            ? slope * a
            : WingClMax * Math.Max(0.5, 1.0 - 0.5 * (a - stall) / stall);
        return Math.Sign(alphaRad) * cl;
    }

    /// <summary>Wing drag coefficient: profile plus induced.</summary>
    public static double WingCd(double aspectRatio, double cl) =>
        WingCd0 + cl * cl / (Math.PI * aspectRatio * WingOswald);
}
