#ifndef LUNAR_LANDER_H
#define LUNAR_LANDER_H

#include <gegelati.h>

#include "lunarWorld.h"

/**
 * \brief Lunar Lander environment, with the reward of gymnasium.
 *
 * The environment implements LunarLander-v3 of gymnasium (without wind by
 * default) on top of a Box2D world (see LunarWorld).
 *
 * The data source is an array of 8 doubles: the normalised position (x, y),
 * the normalised velocity (x, y), the angle, the normalised angular velocity,
 * and the ground contact of the left and right legs (0 or 1).
 *
 * As gymnasium, the actions are discretized or continuous (see the constructor):
 * - discretized: one action among 4: 0 do nothing, 1 fire the left engine, 2
 *   fire the main engine, 3 fire the right engine, at full power.
 * - continuous: 2 doubles in [-1, 1]. The main engine fires if the first is
 *   above 0, at a power from 50% (0) to 100% (1). The left (right) engine
 *   fires if the second is below -0.5 (above 0.5), at a power from 50% (0.5)
 *   to 100% (1).
 *
 * The reward of an action is the progress of the shaping (closer to the pad,
 * slower, straighter, legs on the ground), minus 0.3 for the main engine and
 * 0.03 for a side engine. The episode ends with a reward of -100 on a crash or
 * when leaving the screen, and of +100 when the lander comes to rest.
 */
class LunarLander : public Evaluation::ReinforcementEnvironment
{
private:
	/// Simulation frequency, in steps per second.
	static constexpr int FPS = 50;
	/// Amplitude of the random initial impulse applied to the lander.
	static constexpr double INITIAL_RANDOM = 1000.0;
	/// Pixels-to-metres conversion factor used by the Box2D world.
	static constexpr double SCALE = 30.0;
	/// Whether wind and turbulence are applied (disabled in the published setup).
	static constexpr bool ENABLE_WIND = false;
	/// Magnitude of the horizontal wind force.
	static constexpr double WIND_POWER = 15.0;
	/// Magnitude of the wind torque.
	static constexpr double TURBULENCE_POWER = 1.5;
	/// Vertical offset of the main engine application point.
	static constexpr int MAIN_ENGINE_Y_LOCATION = 4;
	/// Power of the main engine impulse.
	static constexpr double MAIN_ENGINE_POWER = 13.0;
	/// Height of the side engine application point.
	static constexpr int SIDE_ENGINE_HEIGHT = 14;
	/// Horizontal distance of the side engines from the lander centre.
	static constexpr int SIDE_ENGINE_AWAY = 12;
	/// Power of a side engine impulse.
	static constexpr float SIDE_ENGINE_POWER = 0.6f;

	/// Whether the actions are discretized (one action among 4) or continuous (2 doubles).
	const bool discretizedActions;

	/// Randomness control
	RNG::RNG rng;

	/// Reward of the last action.
	double lastReward = 0.0;

	/// Whether the shaping of a previous action is known (false before the first action).
	bool hasPrevShaping = false;

	/// Shaping of the previous action, used to compute the shaping reward.
	double prevShaping = 0.0;

	/// Current wind index (only used when ENABLE_WIND is true).
	int windIndex = 0;

	/// Current turbulence index (only used when ENABLE_WIND is true).
	int torqueIndex = 0;

	/// Box2D world of the current episode, owned by the environment.
	LunarWorld* lunarWorld = nullptr;

	/// \name Observation setters
	/// @{
	void setXPosition(double newValue);
	void setYPosition(double newValue);
	void setXVelocity(double newValue);
	void setYVelocity(double newValue);
	void setAngle(double newValue);
	void setAngularVelocity(double newValue);
	void setLeftContact(double newValue);
	void setRightContact(double newValue);
	/// @}

	/// Write the state of the lander into the data source.
	void observationSetting();

	/// Destroy the Box2D world, if any.
	void destroy();

protected:
	/// Inherited via ReinforcementEnvironment
	virtual void applyAction(const Data::DataValue& action) override;

public:
	/// Maximum number of actions per episode (as gymnasium).
	static constexpr uint64_t MAX_STEPS = 1000;

	/**
	 * \brief Constructor, the environment is reset with the seed 0.
	 *
	 * \param[in] discretizedActions whether the actions are discretized (the
	 * default, as gymnasium) or continuous.
	 */
	LunarLander(bool discretizedActions = true)
		: ReinforcementEnvironment(
			{Dimensions::Requirement(Data::DataType::type<double>({8}))},
			discretizedActions
				? Dimensions::Requirement(Data::DataType::type<size_t>(),
					Constraints::NumericRange<size_t>::between(0, 3))
				: Dimensions::Requirement(Data::DataType::type<double>({2}),
					Constraints::NumericRange<double>::between(-1.0, 1.0)),
			MAX_STEPS),
		discretizedActions{discretizedActions}
	{
		this->dataSources.push_back(Data::DataValue::array1d(std::vector<double>(8, 0.0)));
		this->reset(0);
	};

	/// Destructor, destroys the Box2D world.
	~LunarLander() { this->destroy(); };

	/// \name Observation getters
	/// @{
	double getXPosition() const;
	double getYPosition() const;
	double getXVelocity() const;
	double getYVelocity() const;
	double getAngle() const;
	double getAngleVelocity() const;
	double getLeftContact() const;
	double getRightContact() const;
	/// @}

	/**
	 * \brief Reset the environment for a new episode.
	 *
	 * Builds a new world (terrain from the seed), gives a random impulse to
	 * the lander, and steps once doing nothing (as gymnasium).
	 */
	virtual void reset(size_t seed = 0) override;

	/// Inherited via ReinforcementEnvironment
	virtual double getLastReward() const override;

	/// Inherited via ReinforcementEnvironment
	virtual bool isCopyable() const override;

	/// Inherited via ReinforcementEnvironment
	virtual std::shared_ptr<Evaluation::ReinforcementEnvironment> cloneSharedPtr() const override;

	/// Has the lander crashed, left the screen, or come to rest.
	virtual bool isTerminal() const override;
};

#endif // LUNAR_LANDER_H
