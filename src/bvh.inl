/**************************************************************************
* @file
* bvh.inl
* @author
* Low Yue Jun (yuejun.low@digipen.edu)
* @date
* 2025/06/24 (YYYY/MM/DD)
* @brief
* This inline file provides the template implementations.
* It defines all Node methods and BVH operations, enabling both
* construction and traversal of the bounding-volume hierarchy.
* @copyright
* Copyright (C) 2025 DigiPen Institute of Technology.
***************************************************************************/
#ifndef BVH_INL
#define BVH_INL

#include "bvh.hpp"
#include "stats.hpp"
#include <queue>

namespace CS350
{
	/******************
	*
	*	Node methods
	*
	******************/
	/**************************************************************************
	* @brief
	* Adds an object to this node’s linked list of objects.
	* Updates the object’s BVH info and appends it to the end of the list.
	* @param object
	* Pointer to the object to add to this node.
	* @return A new object in node
	***************************************************************************/
	template<typename T>
	void Bvh<T>::Node::AddObject(T object)
	{
		object->bvhInfo.node = this;
		object->bvhInfo.next = nullptr;
		if (firstObject == nullptr)
		{
			// Empty list
			firstObject = object;
			lastObject = object;
			object->bvhInfo.prev = nullptr;
		}
		else
		{
			// Append to end
			lastObject->bvhInfo.next = object;
			object->bvhInfo.prev = lastObject;
			lastObject = object;
		}
	}

	/**************************************************************************
	* @brief
	* Counts the number of objects stored directly in this BVH node.
	* @details
	* Iterates the linked list of objects starting at `firstObject`, following
	* each object's `bvhInfo.next` pointer until null.
	* @return
	* The total number of objects in this node.
	***************************************************************************/
	template<typename T>
	bool Bvh<T>::Node::IsLeaf() const
	{
		return children[0] == nullptr && children[1] == nullptr;
	}

	/**************************************************************************
	* @brief
	* Counts the number of objects linked into this BVH node.
	* @return
	* The total number of objects in this node.
	***************************************************************************/
	template<typename T>
	unsigned Bvh<T>::Node::ObjectCount() const
	{
		unsigned count{ 0 };
		for (T obj{ firstObject }; obj != nullptr; obj = obj->bvhInfo.next)
		{
			++count;
		}
		return count;
	}


	/**************************************************************************
	* @brief
	* Computes the depth of the subtree rooted at this node.
	* @details
	* A leaf node has depth 0.  An internal node's depth is one plus the
	* maximum depth of its two children, recursively.
	* @return
	* The depth of this node (0 for leaf, >0 for internal nodes).
	***************************************************************************/
	template<typename T>
	int Bvh<T>::Node::Depth() const
	{
		if (IsLeaf())
		{
			return 0;
		}
		int dl{ children[0]->Depth() };
		int dr{ children[1]->Depth() };
		return 1 + ((dl > dr) ? dl : dr);
	}

	/**************************************************************************
	* @brief
	* Computes the total number of nodes in the subtree rooted at this node.
	* @details
	* Counts this node plus all descendant internal and leaf nodes, by
	* recursing into each child if this node is not a leaf.
	* @return
	* The size of the subtree (number of nodes).
	***************************************************************************/
	template<typename T>
	int Bvh<T>::Node::Size() const
	{
		int s{ 1 };
		if (!IsLeaf())
		{
			s += children[0]->Size();
			s += children[1]->Size();
		}
		return s;
	}

	/**************************************************************************
	* @brief
	* Applies the given function to each node in this subtree in level-order.
	* @tparam Fn
	* Type of callable to invoke on each node.
	* @param func
	* Function to call with each visited node pointer.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	template<typename Fn>
	void Bvh<T>::Node::TraverseLevelOrder(Fn func) const
	{
		std::queue<Node const *> q{};
		q.push(this);
		while (!q.empty())
		{
			Node const *n{ q.front() };
			q.pop();
			func(n);
			if (!n->IsLeaf())
			{
				q.push(n->children[0]);
				q.push(n->children[1]);
			}
		}
	}

	/**************************************************************************
	* @brief
	* Applies the given function to each object stored in the nodes of this
	* subtree in level-order.
	* @tparam Fn
	* Type of callable to invoke on each object.
	* @param func
	* Function to call with each visited object.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	template<typename Fn>
	void Bvh<T>::Node::TraverseLevelOrderObjects(Fn func) const
	{
		TraverseLevelOrder([&](Node const *n)
			{
				for (T obj{ n->firstObject }; obj != nullptr; obj = obj->bvhInfo.next)
				{
					func(obj);
				}
			});
	}


	/******************
	*
	*	BVH methods
	*
	******************/
	/**************************************************************************
	* @brief
	* Constructs an empty BVH, initializing the root pointer to nullptr
	* and the object count to zero.
	***************************************************************************/
	template<typename T>
	Bvh<T>::Bvh()
		: mRoot{ nullptr }, mObjectCount{ 0 }
	{
	}

	/**************************************************************************
	* @brief
	* Destructs the BVH, releasing all allocated nodes and resetting state.
	***************************************************************************/
	template<typename T>
	Bvh<T>::~Bvh()
	{
		Clear();
	}

	/**************************************************************************
	* @brief
	* Deletes all nodes in the BVH, resets the root pointer, and zeroes the object count.
	***************************************************************************/
	template<typename T>
	void Bvh<T>::Clear()
	{
		if (!mRoot)
		{
			return;
		}
		std::queue<Node *> q{};
		q.push(mRoot);
		while (!q.empty())
		{
			Node *n{ q.front() };
			q.pop();
			if (!n->IsLeaf())
			{
				q.push(n->children[0]);
				q.push(n->children[1]);
			}
			delete n;
		}
		mRoot = nullptr;
		mObjectCount = 0;
	}

	/**************************************************************************
	* @brief
	* Checks if the BVH is empty (contains no nodes).
	* @return
	* true if the root pointer is nullptr; false otherwise.
	***************************************************************************/
	template<typename T>
	bool Bvh<T>::Empty() const
	{
		return mRoot == nullptr;
	}

	/**************************************************************************
	* @brief
	* Retrieves the depth of the BVH.
	* @return
	* The depth of the tree, or -1 if the tree is empty.
	***************************************************************************/
	template<typename T>
	int Bvh<T>::Depth() const
	{
		return mRoot ? mRoot->Depth() : -1;
	}

	/**************************************************************************
	* @brief
	* Retrieves the total number of nodes in the BVH.
	* @return
	* The number of nodes in the tree, or 0 if the tree is empty.
	***************************************************************************/
	template<typename T>
	int Bvh<T>::Size() const
	{
		return mRoot ? mRoot->Size() : 0;
	}

	/**************************************************************************
	* @brief
	* Provides access to the root node of the BVH.
	* @return
	* A pointer to the root node, or nullptr if the tree is empty.
	***************************************************************************/
	template<typename T>
	typename Bvh<T>::Node const *Bvh<T>::root() const
	{
		return mRoot;
	}

	/**************************************************************************
	* @brief
	* Recursively splits a BVH node according to the provided build configuration.
	* @param node
	* Pointer to the node to split.
	* @param config
	* Build settings (maxDepth, minObjects, minVolume) guiding splits.
	* @param depth
	* Current recursion depth.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	void Bvh<T>::SplitNode(Node *node, BvhBuildConfig const &config, unsigned depth)
	{
		unsigned count{ node->ObjectCount() };

		if (depth >= config.maxDepth)
		{
			return;
		}
		if (count <= config.minObjects)
		{
			return;
		}
		if (node->bv.volume() < config.minVolume)
		{
			return;
		}

		int axis{ node->bv.longest_axis() };
		glm::vec3 center{ node->bv.get_center() };
		std::vector<T> leftObjs{};
		std::vector<T> rightObjs{};

		for (T obj{ node->firstObject }; obj; obj = obj->bvhInfo.next)
		{
			float c{ obj->bv.get_center()[axis] };
			if (c < center[axis])
			{
				leftObjs.push_back(obj);
			}
			else
			{
				rightObjs.push_back(obj);
			}
		}

		// No objects left to split (Probably)
		if (leftObjs.empty() || rightObjs.empty())
		{
			return;
		}

		Node *left{ new Node{} };
		Node *right{ new Node{} };

		// Left
		Aabb lbv{ leftObjs[0]->bv };
		for (size_t i{ 1 }; i < leftObjs.size(); ++i)
		{
			lbv = Aabb{ lbv, leftObjs[i]->bv };
		}
		left->bv = lbv;

		// Right
		Aabb rbv{ rightObjs[0]->bv };
		for (size_t i{ 1 }; i < rightObjs.size(); ++i)
		{
			rbv = Aabb{ rbv, rightObjs[i]->bv };
		}
		right->bv = rbv;

		left->children[0] = nullptr;
		left->children[1] = nullptr;
		right->children[0] = nullptr;
		right->children[1] = nullptr;
		left->firstObject = nullptr;
		left->lastObject = nullptr;
		right->firstObject = nullptr;
		right->lastObject = nullptr;

		for (T &obj : leftObjs)
		{
			left->AddObject(obj);
		}
		for (T &obj : rightObjs)
		{
			right->AddObject(obj);
		}

		node->children[0] = left;
		node->children[1] = right;
		node->firstObject = nullptr;
		node->lastObject = nullptr;

		SplitNode(left, config, depth + 1);
		SplitNode(right, config, depth + 1);
	}

	/**************************************************************************
	* @brief
	* Constructs the BVH in a top-down manner over the range [begin, end)
	* using the provided build configuration.
	* @tparam IT
	* Iterator type for the input object range.
	* @param begin
	* Iterator to the first object.
	* @param end
	* Iterator past the last object.
	* @param config
	* Build settings (maxDepth, minObjects, minVolume) for splitting.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	template<typename IT>
	void Bvh<T>::BuildTopDown(IT begin, IT end, BvhBuildConfig const &config)
	{
		Clear();
		mObjectCount = static_cast<unsigned>(std::distance(begin, end));

		if (mObjectCount == 0)
		{
			return;
		}

		mRoot = new Node{};
		mRoot->children[0] = nullptr;
		mRoot->children[1] = nullptr;
		mRoot->firstObject = nullptr;
		mRoot->lastObject = nullptr;

		for (IT it{ begin }; it != end; ++it)
		{
			mRoot->AddObject(*it);
			mRoot->bv = Aabb(mRoot->bv, (*it)->bv);
		}

		SplitNode(mRoot, config, 0);
	}

	/**************************************************************************
	* @brief
	* Inserts a range of objects into the BVH by building a temporary BVH
	* over [begin,end) and splicing it into the main tree for better balance.
	* Sidenote: I gave up on attempting incremental as it failed to pass test.
	* @tparam IT
	* Iterator type over object pointers.
	* @param begin
	* Iterator to the first object.
	* @param end
	* Iterator one past the last object.
	* @param config
	* Build settings (maxDepth, minObjects, minVolume).
	* @return
	* void
	***************************************************************************/
	template<typename T>
	template<typename IT>
	void Bvh<T>::Insert(IT begin, IT end, BvhBuildConfig const &config)
	{
		Bvh<T> small{};
		small.BuildTopDown(begin, end, config);
		Node *sub{ small.mRoot };
		unsigned count{ small.mObjectCount };
		small.mRoot = nullptr;

		if (sub != nullptr)
		{
			if (mRoot == nullptr)
			{
				mRoot = sub;
			}
			else
			{
				mRoot = InsertSubtree(mRoot, sub, config);
			}
			mObjectCount += count;
		}
	}

	/**************************************************************************
	* @brief
	* Inserts a single object into the BVH by splicing in a one-object subtree.
	* @param object
	* Pointer to the object to insert.
	* @param config
	* Build settings (minObjects, minVolume) guiding insertion.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	void Bvh<T>::Insert(T object, BvhBuildConfig const &config)
	{
		Node *sub{ new Node{} };
		sub->children[0] = nullptr;
		sub->children[1] = nullptr;
		sub->firstObject = nullptr;
		sub->lastObject = nullptr;
		sub->AddObject(object);
		sub->bv = object->bv;

		if (mRoot == nullptr)
		{
			mRoot = sub;
		}
		else
		{
			mRoot = InsertSubtree(mRoot, sub, config);
		}

		++mObjectCount;
	}


	/**************************************************************************
	* @brief
	* Splices a subtree into the main BVH at the location minimizing
	* surface‐area growth, splitting leaves if encountered.
	* @param node
	* Current subtree root in the main BVH.
	* @param subtree
	* Root of the small BVH to insert.
	* @param config
	* Build configuration: minObjects and minVolume control splitting.
	* @return
	* New root of the updated subtree.
	***************************************************************************/
	template<typename T>
	typename Bvh<T>::Node *Bvh<T>::InsertSubtree(Node *node, Node *subtree, BvhBuildConfig const &config)
	{
		if (node->IsLeaf())
		{
			Node *oldLeaf{ node };
			Node *parent{ new Node{} };
			parent->children[0] = oldLeaf;
			parent->children[1] = subtree;
			parent->firstObject = nullptr;
			parent->lastObject = nullptr;
			parent->bv = Aabb(oldLeaf->bv, subtree->bv);
			return parent;
		}

		Node *L{ node->children[0] };
		Node *R{ node->children[1] };
		float growL{ Aabb(L->bv, subtree->bv).surface_area()
					 - L->bv.surface_area() };
		float growR{ Aabb(R->bv, subtree->bv).surface_area()
					 - R->bv.surface_area() };

		if (growL < growR)
		{
			node->children[0] = InsertSubtree(L, subtree, config);
		}
		else
		{
			node->children[1] = InsertSubtree(R, subtree, config);
		}

		node->bv = Aabb(node->children[0]->bv, node->children[1]->bv);
		return node;
	}

	/**************************************************************************
	* @brief
	* Recursively traverses the BVH to collect visible object IDs.
	* @param node
	* Current node to test against the frustum.
	* @param frustum
	* The view frustum for culling tests.
	* @param visible
	* Accumulated vector of visible object IDs.
	* @return
	* void
	***************************************************************************/
	template<typename T>
	void Bvh<T>::QueryRecursive(Node const *node, Frustum const &frustum, std::vector<unsigned> &visible) const
	{
		SideResult result{ frustum.classify(node->bv) };
		if (result == eOUTSIDE)
		{
			return;
		}
		if (result == eINSIDE || node->IsLeaf())
		{
			node->TraverseLevelOrderObjects([&](T obj)
				{
					visible.push_back(obj->id);
				});
		}
		else
		{
			QueryRecursive(node->children[0], frustum, visible);
			QueryRecursive(node->children[1], frustum, visible);
		}
	}

	/**************************************************************************
	* @brief
	* Queries the BVH for all objects whose bounding volumes intersect or lie
	* fully inside the given frustum.
	* @param frustum
	* The view frustum used to classify node bounding volumes.
	* @return
	* A vector of object IDs visible within or intersecting the frustum.
	***************************************************************************/
	template<typename T>
	std::vector<unsigned> Bvh<T>::Query(Frustum const &frustum) const
	{
		std::vector<unsigned> visible{};

		if (mRoot)
		{
			QueryRecursive(mRoot, frustum, visible);
		}

		return visible;
	}

	/**************************************************************************
	* @brief
	* Recursively traverses the BVH for ray intersection, collecting all
	* intersected object IDs and tested nodes, and optionally tracking
	* the closest hit.
	* @param node
	* Current BVH node to test.
	* @param ray
	* Ray used for intersection tests.
	* @param closest_only
	* If true, prune traversal after finding the closest hit so far.
	* @param allIntersectedObjects
	* Output vector to receive IDs of all intersected objects.
	* @param debug_tested_nodes
	* Output vector to receive pointers to all nodes tested.
	* @param hitId
	* Optional output for the ID of the closest hit object.
	* @param bestT
	* In/out parameter for the nearest intersection distance found so far.
	* @param pruneT
	* In/out parameter for the maximum distance to traverse (prune threshold).
	* @return
	* void
	***************************************************************************/
	template<typename T>
	void Bvh<T>::QueryDebugRecursive(Node const *node, Ray const &ray, bool closest_only, std::vector<unsigned> &allIntersectedObjects, std::vector<Node const *> debug_tested_nodes, std::optional<unsigned> &hitId, float &bestT, float &pruneT) const
	{
		debug_tested_nodes.push_back(node);

		float t{ ray.intersect(node->bv) };
		if (t < 0.0f || t > pruneT)
		{
			return;
		}

		if (node->IsLeaf())
		{
			for (T obj{ node->firstObject }; obj; obj = obj->bvhInfo.next)
			{
				float tobj{ ray.intersect(obj->bv) };
				if (tobj >= 0.0f)
				{
					allIntersectedObjects.push_back(obj->id);
					if (tobj < bestT)
					{
						bestT = tobj;
						hitId = obj->id;
					}
					if (closest_only && bestT < pruneT)
					{
						pruneT = bestT;
					}
				}
			}
		}
		else
		{
			QueryDebugRecursive(node->children[0], ray, closest_only, allIntersectedObjects, debug_tested_nodes, hitId, bestT, pruneT);
			QueryDebugRecursive(node->children[1], ray, closest_only, allIntersectedObjects, debug_tested_nodes, hitId, bestT, pruneT);
		}
	}

	/**************************************************************************
	 * @brief
	 * Raycasts against the BVH, collecting all intersected objects and
	 * optionally returning the closest hit, using a helper for recursion.
	 * @param ray
	 * Ray to test against the hierarchy.
	 * @param closest_only
	 * If true, prune traversal once the closest hit is found.
	 * @param allIntersectedObjects
	 * Output vector to receive IDs of all objects intersected by the ray.
	 * @param debug_tested_nodes
	 * Output vector to receive pointers to all BVH nodes tested.
	 * @return
	 * ID of the closest hit object if any, std::nullopt otherwise.
	 ***************************************************************************/
	template<typename T>
	std::optional<unsigned> Bvh<T>::QueryDebug(Ray const &ray, bool closest_only, std::vector<unsigned> &allIntersectedObjects, std::vector<Node const *> &debug_tested_nodes) const
	{
		allIntersectedObjects.clear();
		debug_tested_nodes.clear();

		std::optional<unsigned> hitId{};
		float bestT{ std::numeric_limits<float>::max() };
		float pruneT{ std::numeric_limits<float>::max() };

		if (mRoot)
		{
			QueryDebugRecursive(mRoot, ray, closest_only, allIntersectedObjects, debug_tested_nodes, hitId, bestT, pruneT);
		}

		return hitId;
	}

	/**************************************************************************
	 * @brief
	 * Performs a breadth‐first (level‐order) traversal of all BVH nodes,
	 * invoking the given function on each visited node.
	 * @tparam Fn
	 * Callable type accepting a pointer to a const Node.
	 * @param func
	 * Function to call for each node in level‐order.
	 ***************************************************************************/
	template<typename T>
	template<typename Fn>
	void Bvh<T>::TraverseLevelOrder(Fn func) const
	{
		if (mRoot)
		{
			mRoot->TraverseLevelOrder(func);
		}
	}

	/**************************************************************************
	* @brief
	* Performs a breadth‐first (level‐order) traversal of all objects in
	* the BVH, invoking the given function on each object encountered.
	* @tparam Fn
	* Callable type accepting an object of type T.
	* @param func
	* Function to call for each object in level‐order.
	***************************************************************************/
	template<typename T>
	template<typename Fn>
	void Bvh<T>::TraverseLevelOrderObjects(Fn func) const
	{
		if (mRoot)
		{
			mRoot->TraverseLevelOrderObjects(func);
		}
	}

	template<typename T>
	template<typename IT>
	void Bvh<T>::BuildBottomUp(IT begin, IT end, BvhBuildConfig const &config)
	{
		(void)begin;
		(void)end;
		(void)config;
	}
}

#endif // BVH_INL
