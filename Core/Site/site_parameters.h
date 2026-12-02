/**
 * @file site_parameters.h
 * @brief Figures for the launch site
 */
#pragma once

namespace site {

    // TODO: Set to the site
    /// Geodetic latitude, degrees north
    inline constexpr double kLatitudeDeg = 45.0;

    // TODO: Set to the site
    /// Height above sea level, m
    inline constexpr double kHeightM = 0.0;

    static_assert(kLatitudeDeg >= -90.0 && kLatitudeDeg <= 90.0, "Latitude is out of range");

    namespace detail {

        /// Taylor series. The last term is below double precision anywhere in -pi/2 to pi/2
        constexpr double sine(double radians) {
            double term = radians;
            double sum = radians;

            for (int n = 1; n < 12; n++) {
                term *= -radians * radians / static_cast<double>((2 * n) * (2 * n + 1));
                sum += term;
            }

            return sum;
        }

        /// Newton's method from 1. Eight steps converge for any argument near 1
        constexpr double rootNearOne(double value) {
            double root = 1.0;

            for (int step = 0; step < 8; step++) {
                root = 0.5 * (root + value / root);
            }

            return root;
        }

        // WGS84 normal gravity, in Somigliana's closed form
        inline constexpr double kEquatorialGravityMps2 = 9.7803253359;
        inline constexpr double kSomiglianaK = 0.00193185265241;
        inline constexpr double kEccentricitySquared = 0.00669437999013;

        // Free air gradient. Local anomalies are usually under 0.01 percent and are left out
        inline constexpr double kGravityLossPerM = 3.086e-6;

        inline constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;

        constexpr double gravityAt(double latitude_deg, double height_m) {
            const double sine_latitude = sine(latitude_deg * kRadiansPerDegree);
            const double sine_squared = sine_latitude * sine_latitude;
            const double sea_level = kEquatorialGravityMps2 * (1.0 + kSomiglianaK * sine_squared) / rootNearOne(1.0 - kEccentricitySquared * sine_squared);

            return sea_level - kGravityLossPerM * height_m;
        }

    } // namespace detail

    /// Gravity at the site, m/s^2
    inline constexpr float g = static_cast<float>(detail::gravityAt(kLatitudeDeg, kHeightM));

    // Sea level gravity runs from about 9.780 at the equator to 9.832 at the poles. G should be around that range
    static_assert(g > 9.75f && g < 9.84f, "Gravity is not plausible for a site on Earth");

} // namespace site
