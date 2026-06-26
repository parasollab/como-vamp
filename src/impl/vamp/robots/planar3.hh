#pragma once

// Copyright (c) 2026, Parasol Lab at the University of Illinois
// Urbana-Champaign
// SPDX-License-Identifier: Apache-2.0
//
// CoMotion addition notice:
// This file was added by Parasol Lab at the University of Illinois
// Urbana-Champaign in 2026 to provide the Planar3 robot model used by
// CoMotion benchmark workloads.

#include <vamp/vector.hh>
#include <vamp/vector/math.hh>
#include <vamp/collision/environment.hh>
#include <vamp/collision/validity.hh>

#include <array>
#include <cmath>
#include <string_view>
#include <utility>
#include <vector>

namespace vamp::robots
{
    struct Planar3
    {
        static constexpr const char *name = "planar3";
        static constexpr std::size_t dimension = 3;
        static constexpr std::size_t n_spheres = 13;
        static constexpr float min_radius = 0.05000000074505806F;
        static constexpr float max_radius = 0.05000000074505806F;
        static constexpr std::size_t resolution = 32;

        static constexpr std::array<std::string_view, dimension> joint_names = {
            "planar3_joint1",
            "planar3_joint2",
            "planar3_joint3"};
        static constexpr const char *end_effector = "ee_sphere";

        using Configuration = FloatVector<dimension>;
        using ConfigurationArray = std::array<FloatT, dimension>;

        struct alignas(FloatVectorAlignment) ConfigurationBuffer
          : std::array<float, Configuration::num_scalars_rounded>
        {
        };

        template <std::size_t rake>
        using ConfigurationBlock = FloatVector<rake, dimension>;

        template <std::size_t rake>
        struct Spheres
        {
            FloatVector<rake, n_spheres> x;
            FloatVector<rake, n_spheres> y;
            FloatVector<rake, n_spheres> z;
            FloatVector<rake, n_spheres> r;
        };

        alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> s_m{
            6.2831854820251465F,
            6.2831854820251465F,
            6.2831854820251465F};

        alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> s_a{
            -3.1415927410125732F,
            -3.1415927410125732F,
            -3.1415927410125732F};

        alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> d_m{
            0.15915493667125702F,
            0.15915493667125702F,
            0.15915493667125702F};

        static constexpr float link_length = 0.3F;
        static constexpr float sphere_radius = 0.05F;
        static constexpr std::array<float, 3> shaft_offsets{0.075F, 0.15F, 0.225F};
        static constexpr std::array<std::size_t, n_spheres> sphere_link_ids{
            0,  // base_sphere
            1,
            1,
            1,  // link1_cylinder
            2,  // joint1_sphere
            3,
            3,
            3,  // link2_cylinder
            4,  // joint2_sphere
            5,
            5,
            5,  // link3_cylinder
            6   // ee_sphere
        };

        inline static void scale_configuration(Configuration &q) noexcept
        {
            q = q * Configuration(s_m) + Configuration(s_a);
        }

        inline static void descale_configuration(Configuration &q) noexcept
        {
            q = (q - Configuration(s_a)) * Configuration(d_m);
        }

        template <std::size_t rake>
        inline static void scale_configuration_block(ConfigurationBlock<rake> &q) noexcept
        {
            q[0] = -3.1415927410125732F + (q[0] * 6.2831854820251465F);
            q[1] = -3.1415927410125732F + (q[1] * 6.2831854820251465F);
            q[2] = -3.1415927410125732F + (q[2] * 6.2831854820251465F);
        }

        template <std::size_t rake>
        inline static void descale_configuration_block(ConfigurationBlock<rake> &q) noexcept
        {
            q[0] = 0.15915493667125702F * (q[0] - -3.1415927410125732F);
            q[1] = 0.15915493667125702F * (q[1] - -3.1415927410125732F);
            q[2] = 0.15915493667125702F * (q[2] - -3.1415927410125732F);
        }

        inline static auto space_measure() noexcept -> float
        {
            return 248.05019767239542F;
        }

        template <std::size_t rake>
        inline static void sphere_fk(const ConfigurationBlock<rake> &q, Spheres<rake> &out) noexcept
        {
            const auto a1 = q[0];
            const auto a2 = q[0] + q[1];
            const auto a3 = q[0] + q[1] + q[2];

            const auto c1 = cos(a1);
            const auto s1 = sin(a1);
            const auto c2 = cos(a2);
            const auto s2 = sin(a2);
            const auto c3 = cos(a3);
            const auto s3 = sin(a3);

            const auto j1x = link_length * c1;
            const auto j1y = link_length * s1;
            const auto j2x = j1x + link_length * c2;
            const auto j2y = j1y + link_length * s2;

            out.x[0] = 0.F;
            out.y[0] = 0.F;
            out.z[0] = 0.F;
            out.r[0] = sphere_radius;

            for (std::size_t i = 0; i < shaft_offsets.size(); ++i)
            {
                out.x[1 + i] = shaft_offsets[i] * c1;
                out.y[1 + i] = shaft_offsets[i] * s1;
                out.z[1 + i] = 0.F;
                out.r[1 + i] = sphere_radius;
            }

            out.x[4] = j1x;
            out.y[4] = j1y;
            out.z[4] = 0.F;
            out.r[4] = sphere_radius;

            for (std::size_t i = 0; i < shaft_offsets.size(); ++i)
            {
                out.x[5 + i] = j1x + shaft_offsets[i] * c2;
                out.y[5 + i] = j1y + shaft_offsets[i] * s2;
                out.z[5 + i] = 0.F;
                out.r[5 + i] = sphere_radius;
            }

            out.x[8] = j2x;
            out.y[8] = j2y;
            out.z[8] = 0.F;
            out.r[8] = sphere_radius;

            for (std::size_t i = 0; i < shaft_offsets.size(); ++i)
            {
                out.x[9 + i] = j2x + shaft_offsets[i] * c3;
                out.y[9 + i] = j2y + shaft_offsets[i] * s3;
                out.z[9 + i] = 0.F;
                out.r[9 + i] = sphere_radius;
            }

            out.x[12] = j2x + link_length * c3;
            out.y[12] = j2y + link_length * s3;
            out.z[12] = 0.F;
            out.r[12] = sphere_radius;
        }

        template <std::size_t rake>
        static auto fkcc(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const ConfigurationBlock<rake> &q) noexcept -> bool
        {
            Spheres<rake> spheres;
            sphere_fk(q, spheres);
            return not environment_collision(environment, spheres) and not self_collision(spheres);
        }

        using Debug = std::
            pair<std::vector<std::vector<std::string>>, std::vector<std::pair<std::size_t, std::size_t>>>;

        template <std::size_t rake>
        static auto fkcc_debug(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const ConfigurationBlock<rake> &q) noexcept -> Debug
        {
            Spheres<rake> spheres;
            sphere_fk(q, spheres);

            Debug output;
            for (std::size_t i = 0; i < n_spheres; ++i)
            {
                output.first.emplace_back(sphere_environment_get_collisions<decltype(q[0])>(
                    environment, spheres.x[i], spheres.y[i], spheres.z[i], spheres.r[i]));
            }

            for (std::size_t i = 0; i < n_spheres; ++i)
            {
                for (std::size_t j = i + 1; j < n_spheres; ++j)
                {
                    if (skips_self_pair(i, j))
                    {
                        continue;
                    }

                    if (sphere_sphere_self_collision<decltype(q[0])>(
                            spheres.x[i],
                            spheres.y[i],
                            spheres.z[i],
                            spheres.r[i],
                            spheres.x[j],
                            spheres.y[j],
                            spheres.z[j],
                            spheres.r[j]))
                    {
                        output.second.emplace_back(i, j);
                    }
                }
            }

            return output;
        }

        template <std::size_t rake>
        inline static bool fkcc_attach(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const ConfigurationBlock<rake> &q) noexcept
        {
            Spheres<rake> spheres;
            sphere_fk(q, spheres);
            if (environment_collision(environment, spheres) or self_collision(spheres))
            {
                return false;
            }

            std::array<FloatVector<rake, 1>, 12> tf;
            end_effector_transform(q, tf);
            collision::set_attachment_pose(environment, to_isometry(tf.data()));

            if (attachment_environment_collision(environment))
            {
                return false;
            }

            for (std::size_t i = 0; i < n_spheres; ++i)
            {
                if (attachment_sphere_collision(environment, spheres.x[i], spheres.y[i], spheres.z[i], spheres.r[i]))
                {
                    return false;
                }
            }

            return true;
        }

        static auto eefk(const std::array<float, 3> &q) noexcept -> Eigen::Isometry3f
        {
            const auto a1 = q[0];
            const auto a2 = q[0] + q[1];
            const auto a3 = q[0] + q[1] + q[2];
            const auto x = link_length * std::cos(a1) + link_length * std::cos(a2) + link_length * std::cos(a3);
            const auto y = link_length * std::sin(a1) + link_length * std::sin(a2) + link_length * std::sin(a3);

            auto tf = Eigen::Isometry3f::Identity();
            tf.translation() = Eigen::Vector3f(x, y, 0.F);
            tf.linear() = Eigen::AngleAxisf(a3, Eigen::Vector3f::UnitZ()).toRotationMatrix();
            return tf;
        }

    private:
        static constexpr auto disabled_link_pair(std::size_t a, std::size_t b) noexcept -> bool
        {
            return (a == 0 and b == 1) or (a == 1 and b == 2) or (a == 2 and b == 3) or
                   (a == 3 and b == 4) or (a == 4 and b == 5) or (a == 5 and b == 6);
        }

        static constexpr auto skips_self_pair(std::size_t i, std::size_t j) noexcept -> bool
        {
            auto a = sphere_link_ids[i];
            auto b = sphere_link_ids[j];
            if (a > b)
            {
                const auto tmp = a;
                a = b;
                b = tmp;
            }

            return a == b or disabled_link_pair(a, b);
        }

        template <std::size_t rake>
        static auto environment_collision(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const Spheres<rake> &spheres) noexcept -> bool
        {
            for (std::size_t i = 0; i < n_spheres; ++i)
            {
                if (sphere_environment_in_collision(
                        environment, spheres.x[i], spheres.y[i], spheres.z[i], spheres.r[i]))
                {
                    return true;
                }
            }

            return false;
        }

        template <std::size_t rake>
        static auto self_collision(const Spheres<rake> &spheres) noexcept -> bool
        {
            for (std::size_t i = 0; i < n_spheres; ++i)
            {
                for (std::size_t j = i + 1; j < n_spheres; ++j)
                {
                    if (skips_self_pair(i, j))
                    {
                        continue;
                    }

                    if (sphere_sphere_self_collision<decltype(spheres.x[0])>(
                            spheres.x[i],
                            spheres.y[i],
                            spheres.z[i],
                            spheres.r[i],
                            spheres.x[j],
                            spheres.y[j],
                            spheres.z[j],
                            spheres.r[j]))
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        template <std::size_t rake>
        inline static void end_effector_transform(
            const ConfigurationBlock<rake> &q,
            std::array<FloatVector<rake, 1>, 12> &tf) noexcept
        {
            const auto a1 = q[0];
            const auto a2 = q[0] + q[1];
            const auto a3 = q[0] + q[1] + q[2];
            const auto c1 = cos(a1);
            const auto s1 = sin(a1);
            const auto c2 = cos(a2);
            const auto s2 = sin(a2);
            const auto c3 = cos(a3);
            const auto s3 = sin(a3);

            tf[0] = link_length * c1 + link_length * c2 + link_length * c3;
            tf[1] = link_length * s1 + link_length * s2 + link_length * s3;
            tf[2] = 0.F;

            tf[3] = c3;
            tf[4] = s3;
            tf[5] = 0.F;
            tf[6] = -s3;
            tf[7] = c3;
            tf[8] = 0.F;
            tf[9] = 0.F;
            tf[10] = 0.F;
            tf[11] = 1.F;
        }
    };
}  // namespace vamp::robots
