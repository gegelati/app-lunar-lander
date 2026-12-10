#define _USE_MATH_DEFINES // To get M_PI
#include <algorithm>
#include <cmath>
#include <vector>

#include "lunarLander.h"

void LunarLander::setXPosition(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 0);
}

void LunarLander::setYPosition(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 1);
}

void LunarLander::setXVelocity(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 2);
}

void LunarLander::setYVelocity(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 3);
}

void LunarLander::setAngle(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 4);
}

void LunarLander::setAngularVelocity(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 5);
}

void LunarLander::setLeftContact(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 6);
}

void LunarLander::setRightContact(double newValue)
{
	this->dataSources.at(0).setScalarAt<double>(newValue, 7);
}

double LunarLander::getXPosition() const
{
	return this->dataSources.at(0).getScalarAt<double>(0);
}

double LunarLander::getYPosition() const
{
	return this->dataSources.at(0).getScalarAt<double>(1);
}

double LunarLander::getXVelocity() const
{
	return this->dataSources.at(0).getScalarAt<double>(2);
}

double LunarLander::getYVelocity() const
{
	return this->dataSources.at(0).getScalarAt<double>(3);
}

double LunarLander::getAngle() const
{
	return this->dataSources.at(0).getScalarAt<double>(4);
}

double LunarLander::getAngleVelocity() const
{
	return this->dataSources.at(0).getScalarAt<double>(5);
}

double LunarLander::getLeftContact() const
{
	return this->dataSources.at(0).getScalarAt<double>(6);
}

double LunarLander::getRightContact() const
{
	return this->dataSources.at(0).getScalarAt<double>(7);
}

void LunarLander::destroy()
{
	if (lunarWorld != nullptr) {
		lunarWorld->destroy();
		delete lunarWorld;
		lunarWorld = nullptr;
	}
}

void LunarLander::reset(size_t seed)
{
	this->rng.setSeed(seed);

	// Replace the world of the previous episode
	destroy();
	lunarWorld = new LunarWorld(&this->rng);
	// Initial pulse
	lunarWorld->lander->ApplyForceToCenter(
		b2Vec2(rng.getDouble(-INITIAL_RANDOM, INITIAL_RANDOM), rng.getDouble(-INITIAL_RANDOM, INITIAL_RANDOM)), true);
	// Reset wind (if used).
	if (ENABLE_WIND) {
		windIndex = this->rng.getInt32(-9999, 9999);
		torqueIndex = this->rng.getInt32(-9999, 9999);
	}

	// Reset states
	observationSetting();

	lunarWorld->gameOver = false;
	hasPrevShaping = false;
	prevShaping = 0.0;

	// As gymnasium, the reset ends with a step doing nothing: the first observation is after the initial impulse,
	// and the shaping is known for the reward of the first action.
	this->applyAction(this->discretizedActions ? Data::DataValue::scalar<size_t>(0)
		: Data::DataValue::array1d(std::vector<double>{0.0, 0.0}));
	lastReward = 0.0;
}

void LunarLander::applyAction(const Data::DataValue& action)
{
	// Engines fired by the action, with their power in [0.5, 1] (0 if not fired), as gymnasium.
	// - Discretized: 0 nothing, 1 left engine, 2 main engine, 3 right engine, at full power.
	// - Continuous: the main engine fires if action[0] > 0, the left (right) engine if action[1] < -0.5 (> 0.5).
	double mainPower = 0.0;
	double sidePower = 0.0;
	int direction = 0;
	if (this->discretizedActions) {
		const int actionID = (int)action.getScalar<size_t>();
		if (actionID == 2) {
			mainPower = 1.0;
		}
		else if (actionID == 1 || actionID == 3) {
			direction = actionID - 2;
			sidePower = 1.0;
		}
	}
	else {
		const double mainAction = action.view().getScalarAt<double>(0);
		const double sideAction = action.view().getScalarAt<double>(1);
		if (mainAction > 0.0) {
			mainPower = (std::clamp(mainAction, 0.0, 1.0) + 1.0) * 0.5;
		}
		if (std::abs(sideAction) > 0.5) {
			direction = (sideAction > 0.0) ? 1 : -1;
			sidePower = std::clamp(std::abs(sideAction), 0.5, 1.0);
		}
	}

	// Apply wind if enabled
	if (ENABLE_WIND && !(getLeftContact() || getRightContact())) {
		double windMag = std::tanh(std::sin(0.02 * windIndex) + std::sin(M_PI * 0.01 * windIndex)) * WIND_POWER;
		windIndex += 1;
		lunarWorld->lander->ApplyForceToCenter(b2Vec2(windMag, 0.0), true);

		double torqueMag = std::tanh(std::sin(0.02 * torqueIndex) + std::sin(M_PI * 0.01 * torqueIndex)) * TURBULENCE_POWER;
		torqueIndex += 1;
		lunarWorld->lander->ApplyTorque(torqueMag, true);
	}

	double tip[2] = {std::sin(lunarWorld->lander->GetAngle()), std::cos(lunarWorld->lander->GetAngle())};
	double side[2] = {-tip[1], tip[0]};

	double dispersion[2] = {this->rng.getDouble(-1.0, +1.0) / SCALE, this->rng.getDouble(-1.0, +1.0) / SCALE};

	// Main engine action
	if (mainPower > 0.0) {
		double ox = tip[0] * (MAIN_ENGINE_Y_LOCATION / SCALE + 2 * dispersion[0]) + side[0] * dispersion[1];
		double oy = -tip[1] * (MAIN_ENGINE_Y_LOCATION / SCALE + 2 * dispersion[0]) - side[1] * dispersion[1];
		b2Vec2 impulsePos = b2Vec2(lunarWorld->lander->GetPosition().x + ox, lunarWorld->lander->GetPosition().y + oy);
		lunarWorld->lander->ApplyLinearImpulse(
			b2Vec2(-ox * MAIN_ENGINE_POWER * mainPower, -oy * MAIN_ENGINE_POWER * mainPower), impulsePos, true);
	}

	// Side engine action
	if (sidePower > 0.0) {
		double ox = tip[0] * dispersion[0] + side[0] * (3 * dispersion[1] + direction * SIDE_ENGINE_AWAY / SCALE);
		double oy = -tip[1] * dispersion[0] - side[1] * (3 * dispersion[1] + direction * SIDE_ENGINE_AWAY / SCALE);
		b2Vec2 impulsePos = b2Vec2(lunarWorld->lander->GetPosition().x + ox - tip[0] * 17 / SCALE,
			lunarWorld->lander->GetPosition().y + oy + tip[1] * SIDE_ENGINE_HEIGHT / SCALE);
		lunarWorld->lander->ApplyLinearImpulse(
			b2Vec2(-ox * SIDE_ENGINE_POWER * sidePower, -oy * SIDE_ENGINE_POWER * sidePower), impulsePos, true);
	}

	// Apply change in the world
	lunarWorld->world->Step(1.0 / FPS, 6 * 30, 2 * 30);

	// Set states
	observationSetting();

	// Reward of gymnasium: progress of the shaping, minus the fuel used.
	double reward = 0.0;
	double shaping = -100 * std::sqrt(std::pow(getXPosition(), 2) + std::pow(getYPosition(), 2))
		- 100 * std::sqrt(std::pow(getXVelocity(), 2) + std::pow(getYVelocity(), 2))
		- 100 * std::abs(getAngle())
		+ 10 * lunarWorld->leg1GroundContact
		+ 10 * lunarWorld->leg2GroundContact;
	if (hasPrevShaping) {
		reward = shaping - prevShaping;
	}
	prevShaping = shaping;
	hasPrevShaping = true;

	reward -= 0.3 * mainPower;
	reward -= 0.03 * sidePower;

	// End of the episode: crash or out of the screen, or at rest (as gymnasium, at rest wins over a crash).
	if (lunarWorld->gameOver || std::abs(getXPosition()) >= 1.0) {
		reward = -100;
	}
	if (!(lunarWorld->lander->IsAwake())) {
		reward = 100;
	}

	this->lastReward = reward;
}

void LunarLander::observationSetting()
{
	auto pos = lunarWorld->lander->GetPosition();
	auto vel = lunarWorld->lander->GetLinearVelocity();
	double xPosition = (pos.x - LunarWorld::VIEWPORT_W / LunarWorld::SCALE / 2) / (LunarWorld::VIEWPORT_W / LunarWorld::SCALE / 2);
	this->setXPosition(xPosition);
	double yPosition = (pos.y - (lunarWorld->helipadY + LunarWorld::LEG_DOWN / LunarWorld::SCALE)) / (LunarWorld::VIEWPORT_H / LunarWorld::SCALE / 2);
	this->setYPosition(yPosition);
	double xVelocity = vel.x * (LunarWorld::VIEWPORT_W / LunarWorld::SCALE / 2) / FPS;
	this->setXVelocity(xVelocity);
	double yVelocity = vel.y * (LunarWorld::VIEWPORT_H / LunarWorld::SCALE / 2) / FPS;
	this->setYVelocity(yVelocity);
	double angle = lunarWorld->lander->GetAngle();
	this->setAngle(angle);
	double angularVelocity = 20.0 * lunarWorld->lander->GetAngularVelocity() / FPS;
	this->setAngularVelocity(angularVelocity);
	this->setLeftContact(lunarWorld->leg1GroundContact);
	this->setRightContact(lunarWorld->leg2GroundContact);
}

bool LunarLander::isCopyable() const
{
	return true;
}

double LunarLander::getLastReward() const
{
	return this->lastReward;
}

std::shared_ptr<Evaluation::ReinforcementEnvironment> LunarLander::cloneSharedPtr() const
{
	// The data sources and the world cannot be copied, a new environment is built (it is reset before each
	// evaluation).
	return std::make_shared<LunarLander>(this->discretizedActions);
}

bool LunarLander::isTerminal() const
{
	// Crash or out of the screen, or at rest.
	return lunarWorld->gameOver || std::abs(getXPosition()) >= 1.0 || !(lunarWorld->lander->IsAwake());
}
