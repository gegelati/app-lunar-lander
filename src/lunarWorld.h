#ifndef LUNAR_WORLD_H
#define LUNAR_WORLD_H

#include <box2d/box2d.h>
#include <gegelati.h>

class LunarWorld;

/**
 * \brief Box2D contact listener forwarding collisions to a LunarWorld.
 *
 * The listener sets LunarWorld::gameOver when the lander body touches the
 * ground, and maintains the left/right leg ground-contact flags.
 */
class ContactDetector : public b2ContactListener
{
public:
	/// World to notify.
	LunarWorld* env;

	/**
	 * \brief Constructor of a listener attached to a world.
	 *
	 * \param[in] env World to notify.
	 */
	ContactDetector(LunarWorld* env) : env(env) {};

	/// Constructor of a listener that is not attached to any world.
	ContactDetector() {};

	/**
	 * \brief Called by Box2D when two fixtures start touching.
	 *
	 * \param[in] contact Description of the contact.
	 */
	void BeginContact(b2Contact* contact);

	/**
	 * \brief Called by Box2D when two fixtures stop touching.
	 *
	 * \param[in] contact Description of the contact.
	 */
	void EndContact(b2Contact* contact);
};

/**
 * \brief Box2D world holding the moon, the lander and its legs.
 *
 * This is the physical side of the Lunar Lander task: a procedural lunar
 * surface, the lander body, its two legs and a contact listener that reports
 * crashes and leg contacts back to the learning environment.
 *
 * The world is created by the constructor and must be released with destroy().
 * All dimensions are expressed in world units obtained by dividing reference
 * pixels by LunarWorld::SCALE.
 */
class LunarWorld
{
public:
	/// Gravity applied to the world, in world units per second squared.
	static constexpr int GRAVITY = -10;
	/// Number of terrain chunks.
	static constexpr int CHUNKS = 11;
	/// Reference viewport width in pixels.
	static constexpr int VIEWPORT_W = 600;
	/// Reference viewport height in pixels.
	static constexpr int VIEWPORT_H = 400;
	/// Pixels-to-world-units conversion factor.
	static constexpr double SCALE = 30.0;
	/// Viewport width in world units.
	static constexpr double W = VIEWPORT_W / SCALE;
	/// Viewport height in world units.
	static constexpr double H = VIEWPORT_H / SCALE;
	/// Collision polygon of the lander (Box2D uses float coordinates, and b2Vec2 is not constexpr).
	static inline const b2Vec2 LANDER_POLY[6] = {
		{static_cast<float>(-14.0 / SCALE), static_cast<float>(+17.0 / SCALE)},
		{static_cast<float>(-17.0 / SCALE), 0.0f},
		{static_cast<float>(-17.0 / SCALE), static_cast<float>(-10.0 / SCALE)},
		{static_cast<float>(+17.0 / SCALE), static_cast<float>(-10.0 / SCALE)},
		{static_cast<float>(+17.0 / SCALE), 0.0f},
		{static_cast<float>(+14.0 / SCALE), static_cast<float>(+17.0 / SCALE)}
	};
	/// Vertical offset of a leg attachment point.
	static constexpr int LEG_DOWN = 18;
	/// Horizontal distance of a leg from the lander centre.
	static constexpr int LEG_AWAY = 20;
	/// Half-width of a leg, in pixels.
	static constexpr int LEG_W = 2;
	/// Half-height of a leg, in pixels.
	static constexpr int LEG_H = 8;
	/// Maximum torque of the leg joints.
	static constexpr int LEG_SPRING_TORQUE = 40;

	/// Random number generator used to build the terrain and start state.
	RNG::RNG* rng;

	/// Height of the helipad in world units.
	double helipadY;
	/// Box2D world owned by this object.
	b2World* world;
	/// Static body holding the ground fixtures.
	b2Body* moon;
	/// Dynamic body of the lander.
	b2Body* lander;
	/// Left leg body.
	b2Body* leg1;
	/// Right leg body.
	b2Body* leg2;
	/// Contact listener attached to world.
	ContactDetector* listener;

	/// Whether the left leg currently touches the ground.
	bool leg1GroundContact;
	/// Whether the right leg currently touches the ground.
	bool leg2GroundContact;

	/// Whether the world has been fully created.
	bool initialised = false;
	/// Set to true when the lander body touches the ground.
	bool gameOver = false;

	/**
	 * \brief Constructor, builds the world, the moon and the lander.
	 *
	 * \param[in] rng Random number generator used for the terrain. It must
	 * outlive the world.
	 */
	LunarWorld(RNG::RNG* rng)
		: rng(rng), world(nullptr), lander(nullptr), leg1(nullptr), leg2(nullptr), listener(nullptr)
	{
		createWorld();
	};

	/**
	 * \brief Destroy all Box2D bodies, the listener and the world.
	 *
	 * Safe to call several times. Afterwards LunarWorld::initialised is false.
	 */
	void destroy();

	/**
	 * \brief Create the Box2D world, install the listener and build the bodies.
	 *
	 * Called by the constructor. It is exposed publicly so that a destroyed
	 * world can be rebuilt.
	 */
	void createWorld();

	/**
	 * \brief Generate the procedural lunar surface and the helipad.
	 *
	 * The surface is made of CHUNKS-1 edge fixtures whose heights are drawn
	 * from the RNG, then smoothed. A flat landing pad is carved around the
	 * centre of the terrain.
	 */
	void createMoon();

	/**
	 * \brief Create the lander body at the top centre of the viewport.
	 *
	 * The method also creates the two legs through createLegs().
	 */
	void createLander();

	/**
	 * \brief Create the two leg bodies and attach them to the lander.
	 *
	 * Each leg is a small box linked to the lander by a limited revolute joint
	 * with a motor, mimicking the Gymnasium lander.
	 */
	void createLegs();
};

#endif // LUNAR_WORLD_H
