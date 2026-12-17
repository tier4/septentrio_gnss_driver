// *****************************************************************************
//
// © Copyright 2025, TIER IV, Inc.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//    1. Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//    2. Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//    3. Neither the name of the copyright holder nor the names of its
//       contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#pragma once

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <algorithm>
#include <deque>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <rcl/time.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>

namespace custom_diagnostic_tasks {
    /**
     * \brief A structure that holds the constructor parameters for the
     * RateBoundStatus class.
     */
    struct RateBoundStatusParam
    {
        RateBoundStatusParam(const double min_freq, const double max_freq) :
            min_frequency(min_freq), max_frequency(max_freq)
        {
        }

        double min_frequency;
        double max_frequency;
    };

    /**
     * \brief Diagnostic task to monitor the rate of events.
     *
     * This diagnostic task monitors the rate of events averaged over about one
     * second, and creates corresponding diagnostics. For rates of about 1 Hz and
     * below, the interval between consecutive events is evaluated. Averaging is
     * necessary for high rates, since transmission jitter of single messages easily
     * exceeds their nominal period. This task categorizes the observed rates into
     * OK/WARN/ERROR according to the value ranges passed via constructor arguments
     */
    class RateBoundStatus : public diagnostic_updater::DiagnosticTask
    {
    private:
        // Helper struct to express state machine nodes
        struct StateBase
        {
            StateBase(const unsigned char lv, const std::string m) :
                level(lv), num_observations(1), msg(m)
            {
            }

            unsigned char level;
            size_t num_observations;
            std::string msg;
        };

        struct Stale : public StateBase
        {
            Stale() :
                StateBase(diagnostic_msgs::msg::DiagnosticStatus::STALE,
                          "Topic has not been received yet")
            {
            }
        };

        struct Ok : public StateBase
        {
            Ok() :
                StateBase(diagnostic_msgs::msg::DiagnosticStatus::OK,
                          "Rate is reasonable")
            {
            }
        };

        struct Warn : public StateBase
        {
            Warn() :
                StateBase(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                          "Rate is within warning range")
            {
            }
        };

        struct Error : public StateBase
        {
            Error() :
                StateBase(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                          "Rate is out of valid range")
            {
            }
        };

        using StateHolder = std::variant<Stale, Ok, Warn, Error>;

    public:
        /**
         * \brief Constructs RateBoundstatus, which inherits
         * diagnostic_updater::DiagnosticTask.
         *
         * \param parent_node The node that will be used to get the clock and the
         * parameters.
         * \param ok_params The pair of min/max frequency for the topic rate to be
         * recognized as "OK".
         * \param warn_params The pair of min/max frequency for the topic rate to be
         * recognized as "WARN". These values should have a wider range than
         * `ok_params`.
         * \param num_frame_transition The number of the successive observations for
         * the status transition. E.g., the status will not be changed from OK to
         * WARN until successive `num_frame_transition` WARNs are observed.
         * \param immediate_error_report If true (default), errors related to the
         * rate bounds will be reported immediately once observed; otherwise, the
         * hysteresis damping method using `num_frame_transition` will be adopted
         * \param name The arbitrary string to be assigned for this diagnostic task.
         * This name will not be exposed in the actual published topics.
         */
        RateBoundStatus(const rclcpp::Node* parent_node,
                        const RateBoundStatusParam& ok_params,
                        const RateBoundStatusParam& warn_params,
                        const size_t num_frame_transition = 1,
                        const bool immediate_error_report = true,
                        const std::string& name = "rate bound check") :
            DiagnosticTask(name), ok_params_(ok_params), warn_params_(warn_params),
            num_frame_transition_(num_frame_transition),
            immediate_error_report_(immediate_error_report),
            num_intervals_(std::max<size_t>(
                1, static_cast<size_t>(ok_params.min_frequency * window_s_))),
            candidate_state_(Stale{}), current_state_(Stale{})
        {
            if (num_frame_transition < 1)
            {
                num_frame_transition_ = 1;
            }

            // Confirm `warn_params` surely has wider range than `ok_params`
            if (warn_params_.min_frequency >= ok_params_.min_frequency ||
                ok_params_.max_frequency >= warn_params_.max_frequency)
            {
                throw std::runtime_error(
                    "Invalid range parameters were detected. warn_params should specify a range "
                    "that includes a range of ok_params.");
            }

            // select clock according to the use_sim_time paramter set to the parent
            bool use_sim_time = false;
            if (parent_node->has_parameter("use_sim_time"))
            {
                use_sim_time = parent_node->get_parameter("use_sim_time").as_bool();
            }
            if (use_sim_time)
            {
                clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
            } else
            {
                clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
            }
        }

        /**
         * \brief Calculate the frequency of how much this function is called
         *
         */
        void tick()
        {
            std::unique_lock<std::mutex> lock(lock_);
            stamps_.push_back(get_now());
            if (stamps_.size() > num_intervals_ + 1)
                stamps_.pop_front();

            // The rate is evaluated once the averaging window is filled
            if (stamps_.size() == num_intervals_ + 1)
                frequency_ = to_frequency(stamps_.back() - stamps_.front());
        }

        /**
         * \brief Counts messages that repeat an already received epoch. They do not
         * contribute to the rate.
         */
        void count_repeated()
        {
            std::unique_lock<std::mutex> lock(lock_);
            ++num_repeated_;
        }

        /**
         * \brief function called every update
         */
        void run(diagnostic_updater::DiagnosticStatusWrapper& stat) override
        {
            std::unique_lock<std::mutex> lock(lock_);

            // classify the current observation
            StateHolder frame_result;
            if (!frequency_)
            {
                frame_result.emplace<Stale>();
            } else
            {
                if (ok_params_.min_frequency < frequency_ &&
                    frequency_ < ok_params_.max_frequency)
                {
                    frame_result.emplace<Ok>();
                } else if ((warn_params_.min_frequency <= frequency_ &&
                            frequency_ <= ok_params_.min_frequency) ||
                           (ok_params_.max_frequency <= frequency_ &&
                            frequency_ <= warn_params_.max_frequency))
                {
                    frame_result.emplace<Warn>();
                } else
                {
                    frame_result.emplace<Error>();
                }
            }

            // check the latest update is valid one
            size_t num_frame_skipped = 0;
            bool is_valid_observation = true;
            if (!stamps_.empty())
            {
                double stamp = get_now();
                double delta = stamp - stamps_.back();
                // Rate if the next message arrived now and filled the window. The
                // oldest interval of a filled window would be dropped then.
                const size_t oldest = (stamps_.size() > num_intervals_) ? 1 : 0;
                double freq_with_gap = to_frequency(stamp - stamps_[oldest]);
                // If the latest update too older than warn_params_ criteria,
                // frame_result fires error
                if (freq_with_gap < warn_params_.min_frequency)
                {
                    frame_result.emplace<Error>();
                    is_valid_observation = false;
                    frequency_ = freq_with_gap;
                    auto max_frame_period_s = 1. / warn_params_.min_frequency;
                    // Minimum frames to assume skipped if 'tick' calls occur at
                    // 'warn_params_.min_frequency'.
                    num_frame_skipped =
                        static_cast<size_t>(delta / max_frame_period_s);
                }
            }

            // If the classify result is same as previous one, count the number of
            // observation Otherwise, update candidate
            if (candidate_state_.index() == frame_result.index())
            { // if result has the same status as candidate
                std::visit([](auto& s) { s.num_observations += 1; },
                           candidate_state_);
            } else
            {
                candidate_state_ = frame_result;
            }

            // Update the current state if
            // - immediate error report is required and the observed state is error
            // - Or the same state is observed multiple times
            if ((immediate_error_report_ &&
                 std::holds_alternative<Error>(candidate_state_)) ||
                (is_valid_observation &&
                 get_num_observations(candidate_state_) >= num_frame_transition_) ||
                (!is_valid_observation &&
                 num_frame_skipped >= num_frame_transition_))
            {
                current_state_ = candidate_state_;
                std::visit([](auto& s) { s.num_observations = 1; },
                           candidate_state_);
            }

            stat.summary(get_level(current_state_), get_msg(current_state_));

            std::stringstream ss;
            ss << std::fixed << std::setprecision(2) << frequency_.value_or(0.0);
            stat.add("Publish rate", ss.str());

            ss.str(""); // reset contents
            ss << get_level_string(get_level(frame_result));
            stat.add("Rate status", ss.str());

            ss.str(""); // reset contents
            ss << std::fixed << std::setprecision(2) << ok_params_.min_frequency;
            stat.add("Minimum OK rate threshold", ss.str());

            ss.str(""); // reset contents
            ss << std::fixed << std::setprecision(2) << ok_params_.max_frequency;
            stat.add("Maximum OK rate threshold", ss.str());

            ss.str(""); // reset contents
            ss << std::fixed << std::setprecision(2) << warn_params_.min_frequency;
            stat.add("Minimum WARN rate threshold", ss.str());

            ss.str(""); // reset contents
            ss << std::fixed << std::setprecision(2) << warn_params_.max_frequency;
            stat.add("Maximum WARN rate threshold", ss.str());

            ss.str(""); // reset contents
            ss << get_num_observations(candidate_state_);
            stat.add("Observed frames", ss.str());

            ss.str(""); // reset contents
            ss << num_frame_skipped;
            stat.add("Assumed skipped frames", ss.str());

            ss.str(""); // reset contents
            ss << num_frame_transition_;
            stat.add("Observed frames transition threshold", ss.str());

            ss.str(""); // reset contents
            ss << num_repeated_;
            stat.add("Repeated messages", ss.str());
        }

    protected:
        RateBoundStatusParam ok_params_;
        RateBoundStatusParam warn_params_;
        size_t num_frame_transition_;
        bool immediate_error_report_;
        //! Duration [s] to average the rate over
        static constexpr double window_s_ = 1.0;
        //! Number of intervals to average the rate over
        size_t num_intervals_;
        //! Number of messages repeating an already received epoch
        size_t num_repeated_ = 0;
        std::optional<double> frequency_;
        //! Times of the latest events, at most num_intervals_ + 1
        std::deque<double> stamps_;
        std::mutex lock_;

        StateHolder candidate_state_;
        StateHolder current_state_;

        std::shared_ptr<rclcpp::Clock> clock_;

        inline double get_now() { return clock_->now().seconds(); }

        //! Rate for num_intervals_ within the given duration [s]
        double to_frequency(double duration) const
        {
            return (duration < 10 * std::numeric_limits<double>::epsilon())
                       ? std::numeric_limits<double>::infinity()
                       : static_cast<double>(num_intervals_) / duration;
        }

        static unsigned char get_level(const StateHolder& state)
        {
            return std::visit([](const auto& s) { return s.level; }, state);
        }

        static size_t get_num_observations(const StateHolder& state)
        {
            return std::visit([](const auto& s) { return s.num_observations; },
                              state);
        }

        static std::string get_msg(const StateHolder& state)
        {
            return std::visit([](const auto& s) { return s.msg; }, state);
        }

        static std::string get_level_string(unsigned char level)
        {
            switch (level)
            {
            case diagnostic_msgs::msg::DiagnosticStatus::OK:
                return "OK";
            case diagnostic_msgs::msg::DiagnosticStatus::WARN:
                return "WARN";
            case diagnostic_msgs::msg::DiagnosticStatus::ERROR:
                return "ERROR";
            case diagnostic_msgs::msg::DiagnosticStatus::STALE:
                return "STALE";
            default:
                return "UNDEFINED";
            }
        }

    }; // class RateBoundStatus

} // namespace custom_diagnostic_tasks