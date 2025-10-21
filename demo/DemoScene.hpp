#ifndef DEMOSCENE_HPP
#define DEMOSCENE_HPP

#include "bvh.hpp"
#include "debug_renderer.hpp"
#include "camera.hpp"
#include <vector>
#include <memory>

namespace CS350
{

	class DemoScene
	{
	public:
	private:
		struct Object;
		using BvhObject = Bvh<Object *>;
		using BvhNode = BvhObject::Node;

		// Scene objects
		struct Object
		{
			unsigned    id; // Object identification
			CS350::Aabb bv; // Bounding volume of the object
			int         meshIndex;
			mat4        m2w;

			// Bvh information
			struct
			{
				Object *next = nullptr; // Next object in the Bvh node
				Object *prev = nullptr; // Previous object in the Bvh node
				BvhNode *node = nullptr; // The node it belongs to
			} bvhInfo;
		};

		struct
		{
			bool                        frustumCulling = true;
			bool                        usingBvh = true;
			bool                        debugDrawAllOutline = false;
			bool                        debugDrawInsideOutline = false;
			bool                        debugDrawNodes = false;
			bool                        debugBvh = true;
			bool                        debugDrawNodeObjects = false;
			bool                        listObjects = false;
			BvhNode const *debugNode = nullptr;
			bool                        debugPreviewLeftNode = false;
			bool                        debugPreviewRightNode = false;
			unsigned                    drawCalls = 0;
			BvhNode const *hoverNode = nullptr;
			std::vector<BvhNode const *> nodeStack;

			bool                        ray_debug = false;
			std::vector<BvhNode const *> ray_intersected_nodes;
			std::vector<unsigned>       ray_all_intersected_objects;
			Object *ray_closest_object = {};
			CS350::Ray                  ray = {};
			bool                        ray_only_closest = false;

			CS350::BvhBuildConfig config;

			void Clear()
			{
				debugNode = nullptr;
				hoverNode = nullptr;
				nodeStack.clear();
				ray_intersected_nodes.clear();
				ray_all_intersected_objects.clear();
				ray_closest_object = {};
			}
		} mOptions;

		std::array<Camera, 2>        mCamera;
		bool usingAuxCamera = 0;
		DebugRenderer mDebug;
		BvhObject     mBvh;

		std::vector<std::shared_ptr<Primitive>> mPrimitives;
		std::vector<std::shared_ptr<Object>>    mObjects;
		std::vector<Aabb>                       mModelBvs;
		std::shared_ptr<Shader>                 mShader;

	public:
		DemoScene();
		~DemoScene();
		void Update();
		void PassDebug();

		Camera const &camera() const
		{
			return mCamera[usingAuxCamera];
		}
		Camera &camera()
		{
			return mCamera[usingAuxCamera];
		}
		std::array<Camera, 2> &GetAllCameras()
		{
			return mCamera;
		}

		// Debug
		auto &debug()
		{
			return mDebug;
		}
		void  ImguiOptions(float dt);
		void  ImguiBvhNode(BvhNode const *node);
		void  CenterCamera(BvhNode const *n);
		void  DebugDrawObjects(BvhNode const *node, vec4 color);
		void  perform_ray_query();

	private:
		void LoadScene();
	};
}

#endif // DEMOSCENE_HPP
