#include <vector>

#include "lunarWorld.h"

void ContactDetector::BeginContact(b2Contact* contact)
{
	b2Body* bodyA = contact->GetFixtureA()->GetBody();
	b2Body* bodyB = contact->GetFixtureB()->GetBody();

	if (env->lander == bodyA || env->lander == bodyB) {
		env->gameOver = true;
	}
	if (env->leg1 == bodyA || env->leg1 == bodyB) {
		env->leg1GroundContact = true;
	}
	if (env->leg2 == bodyA || env->leg2 == bodyB) {
		env->leg2GroundContact = true;
	}
}

void ContactDetector::EndContact(b2Contact* contact)
{
	b2Body* bodyA = contact->GetFixtureA()->GetBody();
	b2Body* bodyB = contact->GetFixtureB()->GetBody();

	if (env->leg1 == bodyA || env->leg1 == bodyB) {
		env->leg1GroundContact = false;
	}
	if (env->leg2 == bodyA || env->leg2 == bodyB) {
		env->leg2GroundContact = false;
	}
}

void LunarWorld::destroy()
{
	if (initialised) {
		world->SetContactListener(nullptr);
		delete listener;
		listener = nullptr;
		b2Body* remainingBody = world->GetBodyList();
		while (remainingBody) {
			b2Body* next = remainingBody->GetNext();
			world->DestroyBody(remainingBody);
			remainingBody = next;
		}
		delete world;
		world = nullptr;
		leg1 = nullptr;
		leg2 = nullptr;
		lander = nullptr;
		moon = nullptr;
		initialised = false;
		gameOver = false;
	}
}

void LunarWorld::createWorld()
{
	world = new b2World(b2Vec2(0, GRAVITY));
	listener = new ContactDetector(this);
	world->SetContactListener(listener);

	createMoon();
	createLander();

	leg1GroundContact = false;
	leg2GroundContact = false;

	initialised = true;
}

void LunarWorld::createMoon()
{
	std::vector<double> height(CHUNKS + 1);
	for (int k = 0; k < CHUNKS + 1; k++) {
		height[k] = rng->getDouble(0, H / 2);
	}
	std::vector<double> chunkX(CHUNKS);
	for (int k = 0; k < CHUNKS; ++k) {
		chunkX[k] = W / (CHUNKS - 1) * k;
	}
	helipadY = H / 4;
	height[CHUNKS / 2 - 2] = helipadY;
	height[CHUNKS / 2 - 1] = helipadY;
	height[CHUNKS / 2 + 0] = helipadY;
	height[CHUNKS / 2 + 1] = helipadY;
	height[CHUNKS / 2 + 2] = helipadY;
	std::vector<double> smoothY(CHUNKS);
	smoothY[0] = 0.33 * (height[CHUNKS] + height[0] + height[1]);
	for (int k = 1; k < CHUNKS; ++k) {
		smoothY[k] = 0.33 * (height[k - 1] + height[k] + height[k + 1]);
	}

	b2BodyDef bodyDef;
	bodyDef.type = b2_staticBody;
	moon = world->CreateBody(&bodyDef);

	b2EdgeShape edgeShape;
	edgeShape.SetTwoSided(b2Vec2(0.0, 0.0), b2Vec2(W, 0.0));
	b2FixtureDef fixtureDef;
	fixtureDef.shape = &edgeShape;
	fixtureDef.density = 0.0;
	fixtureDef.friction = 0.2; // Default friction, as gymnasium (only the terrain chunks have 0.1).
	b2Filter filter;
	filter.categoryBits = 0x0001;
	filter.maskBits = 0xFFFF;
	fixtureDef.filter = filter;
	moon->CreateFixture(&fixtureDef);

	for (int k = 0; k < CHUNKS - 1; k++) {
		b2Vec2 p1 = b2Vec2(chunkX[k], smoothY[k]);
		b2Vec2 p2 = b2Vec2(chunkX[k + 1], smoothY[k + 1]);
		b2EdgeShape chunkShape;
		chunkShape.SetTwoSided(p1, p2);
		b2FixtureDef chunkFixtureDef;
		chunkFixtureDef.shape = &chunkShape;
		chunkFixtureDef.density = 0;
		chunkFixtureDef.friction = 0.1;
		b2Filter chunkFilter;
		chunkFilter.categoryBits = 0x0001;
		chunkFilter.maskBits = 0xFFFF;
		chunkFixtureDef.filter = chunkFilter;
		moon->CreateFixture(&chunkFixtureDef);
	}
}

void LunarWorld::createLander()
{
	double initialY = H;
	double initialX = W / 2;

	b2BodyDef bodyDef;
	bodyDef.type = b2_dynamicBody;
	bodyDef.position.Set(initialX, initialY);
	bodyDef.angle = 0.0;
	lander = world->CreateBody(&bodyDef);
	b2PolygonShape polygonShape;
	polygonShape.Set(LANDER_POLY, 6);
	b2FixtureDef fixtureDef;
	fixtureDef.shape = &polygonShape;
	fixtureDef.density = 5.0;
	fixtureDef.friction = 0.1;
	b2Filter filter;
	filter.categoryBits = 0x0010;
	filter.maskBits = 0x001;
	fixtureDef.filter = filter;
	fixtureDef.restitution = 0;
	lander->CreateFixture(&fixtureDef);

	createLegs();
}

void LunarWorld::createLegs()
{
	double initialY = H;
	double initialX = W / 2;

	for (int k = 0; k < 2; k++) {
		int i = (k == 0) ? -1 : 1;

		b2BodyDef bodyDef;
		bodyDef.type = b2_dynamicBody;
		bodyDef.position.Set(initialX - i * LEG_AWAY / SCALE, initialY);
		bodyDef.angle = i * 0.05;
		auto leg = world->CreateBody(&bodyDef);
		b2PolygonShape polygonShape;
		polygonShape.SetAsBox(LEG_W / SCALE, LEG_H / SCALE);
		b2FixtureDef fixtureDef;
		fixtureDef.shape = &polygonShape;
		fixtureDef.density = 1.0;
		b2Filter filter;
		filter.categoryBits = 0x0020;
		filter.maskBits = 0x001;
		fixtureDef.filter = filter;
		fixtureDef.restitution = 0;
		leg->CreateFixture(&fixtureDef);

		// As gymnasium, the joint is not initialized from the bodies: its reference angle stays 0.
		auto joint = b2RevoluteJointDef();
		joint.bodyA = lander;
		joint.bodyB = leg;
		joint.localAnchorA = b2Vec2(0, 0);
		joint.localAnchorB = b2Vec2(i * LEG_AWAY / SCALE, LEG_DOWN / SCALE);
		joint.enableMotor = true;
		joint.enableLimit = true;
		joint.maxMotorTorque = LEG_SPRING_TORQUE;
		joint.motorSpeed = +0.3 * i;

		if (i == -1) {
			joint.lowerAngle = +0.9 - 0.5;
			joint.upperAngle = +0.9;
		}
		else {
			joint.lowerAngle = -0.9;
			joint.upperAngle = -0.9 + 0.5;
		}

		world->CreateJoint(&joint);
		if (k == 0) {
			leg1 = leg;
		}
		else {
			leg2 = leg;
		}
	}
}
