#ifndef LOOSEQUADTREE_LOOSEQUADTREE_IMPL_H
#define LOOSEQUADTREE_LOOSEQUADTREE_IMPL_H

#include "LooseQuadtree.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <unordered_map>
#include <type_traits>
#include <utility>
#include <vector>

namespace loose_quadtree {
namespace detail {



#define LQT_USE_OWN_ALLOCATOR


class BlocksAllocator {
public:
	const static std::size_t kBlockAlign = alignof(long double);
	const static std::size_t kBlockSize = 16384;
	const static std::size_t kMaxAllowedAlloc = sizeof(void*) * 8;

	BlocksAllocator();
	~BlocksAllocator();
	BlocksAllocator(const BlocksAllocator&) = delete;
	BlocksAllocator& operator=(const BlocksAllocator&) = delete;

	void* Allocate(std::size_t object_size);
	void Deallocate(void* p, std::size_t object_size);
	void ReleaseFreeBlocks();
	template <typename T, typename... Args>
	T* New(Args&&... args);
	template <typename T>
	void Delete(T* p);

private:
	using Block = std::aligned_storage<kBlockSize, kBlockAlign>::type;

	struct BlocksHead {
		std::size_t object_size;
		void* first_empty_slot;
		std::vector<Block*> blocks;

		explicit BlocksHead(std::size_t size) :
			object_size(size),
			first_empty_slot(nullptr) {
		}
	};

	BlocksHead* FindHead(std::size_t object_size);
	BlocksHead* FindOrCreateHead(std::size_t object_size);
	void AllocateNewBlock(BlocksHead& head);
	static std::size_t FindBlockIndex(const std::vector<Block*>& blocks, const void* p);

	std::vector<BlocksHead> size_classes_;
};


template <typename T>
struct BlocksAllocatorAdaptor {
	using value_type = T;
	using pointer = T*;
	using const_pointer = const T*;
	using reference = T&;
	using const_reference = const T&;
	using size_type = std::size_t;
	using difference_type = std::ptrdiff_t;
	template<typename U>
	struct rebind {using other = BlocksAllocatorAdaptor<U>;};

	BlocksAllocatorAdaptor(BlocksAllocator& allocator);
	template <typename U>
	BlocksAllocatorAdaptor(const BlocksAllocatorAdaptor<U>& other);
	template <typename U>
	BlocksAllocatorAdaptor& operator=(const BlocksAllocatorAdaptor<U>& other);

	pointer address(reference r) const {return &r;}
	const_pointer address(const_reference r) const {return &r;}
	size_type max_size() const {return std::numeric_limits<size_type>::max();}
	template <typename U, typename... Args>
	void construct(U* p, Args&&... args) {
		new((void*)p) U(std::forward<Args>(args)...);
	}
	template <typename U>
	void destroy(U* p) {
		p->~U();
	}

	T* allocate(std::size_t n);
	void deallocate(T* p, std::size_t n);

	BlocksAllocator* allocator_;
};


inline BlocksAllocator::BlocksAllocator() {}


inline std::size_t BlocksAllocator::FindBlockIndex(
		const std::vector<Block*>& blocks, const void* p) {
	std::less<const void*> ptr_less;
	auto it = std::upper_bound(blocks.begin(), blocks.end(), p,
		[ptr_less](const void* target, const Block* blk) {
			return ptr_less(target, reinterpret_cast<const void*>(blk));
		});
	assert(it != blocks.begin());
	--it;
	assert(!ptr_less(p, reinterpret_cast<const void*>(*it)) &&
		static_cast<std::size_t>(reinterpret_cast<const char*>(p) -
			reinterpret_cast<const char*>(*it)) < kBlockSize);
	return static_cast<std::size_t>(it - blocks.begin());
}


inline BlocksAllocator::BlocksHead* BlocksAllocator::FindHead(std::size_t object_size) {
	for (std::size_t i = 0; i < size_classes_.size(); i++) {
		if (size_classes_[i].object_size == object_size) {
			return &size_classes_[i];
		}
	}
	return nullptr;
}


inline BlocksAllocator::BlocksHead* BlocksAllocator::FindOrCreateHead(std::size_t object_size) {
	BlocksHead* head = FindHead(object_size);
	if (head != nullptr) {
		return head;
	}
	size_classes_.emplace_back(object_size);
	return &size_classes_.back();
}


inline void BlocksAllocator::AllocateNewBlock(BlocksHead& head) {
	Block* new_block = new Block();
	auto pos = std::lower_bound(
		head.blocks.begin(), head.blocks.end(), new_block, std::less<Block*>());
	head.blocks.insert(pos, new_block);
	const std::size_t empties = kBlockSize / head.object_size;
	head.first_empty_slot = reinterpret_cast<void*>(new_block);
	char* current = reinterpret_cast<char*>(new_block);
	for (std::size_t i = 1; i < empties; i++) {
		char* next = current + head.object_size;
		*reinterpret_cast<void**>(current) = reinterpret_cast<void*>(next);
		current = next;
	}
	*reinterpret_cast<void**>(current) = nullptr;
}


inline BlocksAllocator::~BlocksAllocator() {
	for (auto& head : size_classes_) {
#ifndef NDEBUG
		std::size_t free_count = 0;
		void* cur = head.first_empty_slot;
		while (cur != nullptr) {
			std::size_t idx = FindBlockIndex(head.blocks, cur);
			assert(static_cast<std::size_t>(reinterpret_cast<const char*>(cur) -
				reinterpret_cast<const char*>(head.blocks[idx])) % head.object_size == 0);
			free_count++;
			cur = *reinterpret_cast<void**>(cur);
		}
		assert(free_count == head.blocks.size() * (kBlockSize / head.object_size));
#endif
		for (Block* block : head.blocks) {
			delete block;
		}
	}
}


inline void* BlocksAllocator::Allocate(std::size_t object_size) {
#ifdef LQT_USE_OWN_ALLOCATOR
	assert(object_size <= kMaxAllowedAlloc);
	if (object_size < sizeof(void*)) {
		object_size = sizeof(void*);
	}
	else {
		const std::size_t align = alignof(void*);
		object_size = (object_size + align - 1) & ~(align - 1);
	}
	BlocksHead* head = FindOrCreateHead(object_size);
	if (head->first_empty_slot == nullptr) {
		AllocateNewBlock(*head);
	}
	assert(head->first_empty_slot != nullptr);
	void* slot = head->first_empty_slot;
	head->first_empty_slot = *reinterpret_cast<void**>(slot);
	return slot;
#else
	return reinterpret_cast<void*>(new char[object_size]);
#endif
}


inline void BlocksAllocator::Deallocate(void* p, std::size_t object_size) {
#ifdef LQT_USE_OWN_ALLOCATOR
	assert(object_size <= kMaxAllowedAlloc);
	if (object_size < sizeof(void*)) {
		object_size = sizeof(void*);
	}
	else {
		const std::size_t align = alignof(void*);
		object_size = (object_size + align - 1) & ~(align - 1);
	}
	BlocksHead* head = FindHead(object_size);
	assert(head != nullptr);
#ifndef NDEBUG
	{
		std::size_t idx = FindBlockIndex(head->blocks, p);
		assert(static_cast<std::size_t>(reinterpret_cast<const char*>(p) -
			reinterpret_cast<const char*>(head->blocks[idx])) % object_size == 0);
	}
#endif
	*reinterpret_cast<void**>(p) = head->first_empty_slot;
	head->first_empty_slot = p;
#else
	(void)object_size;
	delete[] reinterpret_cast<char*>(p);
#endif
}


inline void BlocksAllocator::ReleaseFreeBlocks() {
	for (auto& head : size_classes_) {
		if (head.blocks.empty() || head.first_empty_slot == nullptr) {
			continue;
		}
		const std::size_t slots_in_a_block = kBlockSize / head.object_size;
		std::vector<std::size_t> empty_counts(head.blocks.size(), 0);
		bool has_free_block = false;
		void* cur = head.first_empty_slot;
		while (cur != nullptr) {
			std::size_t idx = FindBlockIndex(head.blocks, cur);
			assert(static_cast<std::size_t>(reinterpret_cast<const char*>(cur) -
				reinterpret_cast<const char*>(head.blocks[idx])) % head.object_size == 0);
			if (++empty_counts[idx] >= slots_in_a_block) {
				has_free_block = true;
			}
			cur = *reinterpret_cast<void**>(cur);
		}
		if (!has_free_block) {
			continue;
		}
		void** link = &head.first_empty_slot;
		while (*link != nullptr) {
			std::size_t idx = FindBlockIndex(head.blocks, *link);
			if (empty_counts[idx] >= slots_in_a_block) {
				*link = **reinterpret_cast<void***>(link);
			}
			else {
				link = *reinterpret_cast<void***>(link);
			}
		}
		std::size_t write_idx = 0;
		for (std::size_t i = 0; i < head.blocks.size(); i++) {
			if (empty_counts[i] >= slots_in_a_block) {
				delete head.blocks[i];
			}
			else {
				head.blocks[write_idx++] = head.blocks[i];
			}
		}
		head.blocks.resize(write_idx);
	}
}


template <typename T, typename... Args>
T* BlocksAllocator::New(Args&&... args) {
	return new(Allocate(sizeof(T))) T(std::forward<Args>(args)...);
}


template <typename T>
void BlocksAllocator::Delete(T* p) {
	p->~T();
	Deallocate(p, sizeof(T));
}


template <typename T>
BlocksAllocatorAdaptor<T>::BlocksAllocatorAdaptor(BlocksAllocator& allocator)
	: allocator_(&allocator) {
}

template <typename T>
template <typename U>
BlocksAllocatorAdaptor<T>::BlocksAllocatorAdaptor(const BlocksAllocatorAdaptor<U>& other)
	: allocator_(other.allocator_) {
}

template <typename T>
template <typename U>
BlocksAllocatorAdaptor<T>&
BlocksAllocatorAdaptor<T>::operator=(const BlocksAllocatorAdaptor<U>& other) {
	allocator_ = other.allocator_;
	return *this;
}

template <typename T>
T* BlocksAllocatorAdaptor<T>::allocate(std::size_t n) {
	if (sizeof(T) <= BlocksAllocator::kMaxAllowedAlloc && n == 1) {
		return reinterpret_cast<T*>(allocator_->Allocate(sizeof(T)));
	}
	else {
		return reinterpret_cast<T*>(new char[sizeof(T) * n]);
	}
}

template <typename T>
void BlocksAllocatorAdaptor<T>::deallocate(T* p, std::size_t n) {
	if (sizeof(T) <= BlocksAllocator::kMaxAllowedAlloc && n == 1) {
		allocator_->Deallocate(p, sizeof(T));
	}
	else {
		delete[] reinterpret_cast<char*>(p);
	}
}






template <typename NumberT>
struct MakeDistance { using Type = typename std::make_unsigned<NumberT>::type;};

template <>
struct MakeDistance<float> { using Type = float;};

template <>
struct MakeDistance<double> { using Type = double;};

template <>
struct MakeDistance<long double> { using Type = long double;};



enum class ChildPosition {
	kNone,
	kTopLeft,
	kTopRight,
	kBottomRight,
	kBottomLeft,
};



template <typename ObjectT>
struct ObjectChunk {
	static const std::size_t kCapacity = 7;

	ObjectChunk<ObjectT>* next;
	ObjectT* slots[kCapacity];
};



template <typename ObjectT>
struct TreeNode {
	using Object = ObjectT;
	static_assert(sizeof(ObjectChunk<Object>) <= BlocksAllocator::kMaxAllowedAlloc,
		"ObjectChunk exceeds BlocksAllocator::kMaxAllowedAlloc");

	TreeNode(BlocksAllocator&) :
		top_left(nullptr), top_right(nullptr), bottom_right(nullptr),
		bottom_left(nullptr), objects_head(nullptr)
	{}

	TreeNode<Object>* top_left;
	TreeNode<Object>* top_right;
	TreeNode<Object>* bottom_right;
	TreeNode<Object>* bottom_left;
	ObjectChunk<Object>* objects_head;
};



template <typename NumberT, typename ObjectT>
class ForwardTreeTraversal {
public:
	using Number = NumberT;
	using Object = ObjectT;

	struct TreePosition {
		TreePosition(const BoundingBox<Number>& _bbox, TreeNode<Object>* _node) :
			bounding_box(_bbox), node(_node) {
			current_child = ChildPosition::kNone;
		}

		BoundingBox<Number> bounding_box;
		TreeNode<Object>* node;
		ChildPosition current_child;
	};

	ForwardTreeTraversal();
	void StartAt(TreeNode<Object>* root, const BoundingBox<Number>& root_bounds);
	int GetDepth() const; ///< starting from 0
	TreeNode<Object>* GetNode() const;
	const BoundingBox<Number>& GetNodeBoundingBox() const;
	void GoTopLeft();
	void GoTopRight();
	void GoBottomRight();
	void GoBottomLeft();

protected:
	TreePosition position_;
	int depth_;
};



template <typename NumberT, typename ObjectT>
class FullTreeTraversal : public ForwardTreeTraversal<NumberT, ObjectT> {
public:
	using Number = NumberT;
	using Object = ObjectT;
	using typename ForwardTreeTraversal<Number, Object>::TreePosition;

	void StartAt(TreeNode<Object>* root, const BoundingBox<Number>& root_bounds);
	ChildPosition GetNodeCurrentChild() const;
	void SetNodeCurrentChild(ChildPosition child_position);
	void GoUp();
	void GoTopLeft();
	void GoTopRight();
	void GoBottomRight();
	void GoBottomLeft();
	void GoChild(TreeNode<Object>* child, ChildPosition child_pos,
		const BoundingBox<Number>& child_bounds);

private:
	using ForwardTreeTraversal<Number, Object>::position_;
	using ForwardTreeTraversal<Number, Object>::depth_;

	std::vector<TreePosition> position_stack_;
};



} //detail



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
class
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
Impl {
public:
	enum class QueryType {kIntersects, kInside, kContains, kEndOfQuery};

	Impl();
	void Acquire(typename LooseQuadtree<Number, Object, BoundingBoxExtractor>::Impl* quadtree,
		const BoundingBox<Number>* query_region, QueryType query_type);
	void Release();
	bool IsAvailable() const;
	bool EndOfQuery() const;
	Object* GetCurrent() const;
	void Next();

private:
	using BoundSum = typename std::decay<
		decltype(std::declval<const Number&>() + std::declval<const Number&>())>::type;
	enum class FitType {kNoFit = 0, kPartialFit, kFreeRide};

	FitType NodeFits(const BoundingBox<Number>& node_bounds) const;

	typename LooseQuadtree<Number, Object, BoundingBoxExtractor>::Impl* quadtree_;
	detail::FullTreeTraversal<Number, Object> traversal_;
	detail::ObjectChunk<Object>* object_chunk_;
	detail::ObjectChunk<Object>* object_chunk_prev_;
	std::size_t object_slot_;
	bool chunk_has_live_;
	Object* current_object_;
	BoundingBox<Number> query_region_;
	BoundSum query_right_;
	BoundSum query_bottom_;
	QueryType query_type_;
	int free_ride_from_level_;
};



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
class
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Impl {
public:
	constexpr static int kInternalMinDepth = 4;
	constexpr static int kInternalMaxDepth = (sizeof(long long) * 8 - 1) / 2;
	constexpr static Number kMinimalObjectExtent =
		std::is_integral<Number>::value ? 1 :
			std::numeric_limits<Number>::min() * 16;

	Impl();
	~Impl();
	Impl(const Impl&) = delete;
	Impl& operator=(const Impl&) = delete;

	bool Insert(Object* object);
	bool Update(Object* object);
	bool Remove(Object* object);
	bool Contains(Object* object) const;
	Query QueryIntersectsRegion(const BoundingBox<Number>& region);
	Query QueryInsideRegion(const BoundingBox<Number>& region);
	Query QueryContainsRegion(const BoundingBox<Number>& region);
	const BoundingBox<Number>& GetBoundingBox() const; ///< loose sense bounds
	int GetSize() const;
	void Clear();
	void ForceCleanup();

private:
	friend class Query::Impl;
	using ObjectPointerContainer =
		std::unordered_map<Object*, Object**,
		std::hash<Object*>, std::equal_to<Object*>,
		detail::BlocksAllocatorAdaptor<std::pair<Object *const, Object**>>>;
	using QueryPoolContainer =
		std::deque<typename LooseQuadtree<Number, Object, BoundingBoxExtractor>::Query::Impl>;

	void RecalculateMaximalDepth();
	void DeleteTree();
	Object** InsertIntoTree(Object* object);
	typename Query::Impl* GetAvailableQueryFromPool();

	detail::BlocksAllocator allocator_;
	detail::TreeNode<Object>* root_;
	BoundingBox<Number> bounding_box_;
	ObjectPointerContainer object_pointers_;
	int number_of_objects_;
	int maximal_depth_;
	detail::FullTreeTraversal<Number, Object> internal_traversal_;
	QueryPoolContainer query_pool_;
	int running_queries_; ///< queries which are opened and not at their end
};






template <typename NumberT>
bool
	BoundingBox<NumberT>::
Intersects(const BoundingBox<Number>& other) const {
	return !(
		left + width <= other.left || other.left + other.width <= left ||
		top + height <= other.top || other.top + other.height <= top
		);
}

template <typename NumberT>
bool
	BoundingBox<NumberT>::
Contains(const BoundingBox<Number>& other)  const {
	return left <= other.left && left + width >= other.left + other.width &&
		top <= other.top && top + height >= other.top + other.height;
}

template <typename NumberT>
bool
	BoundingBox<NumberT>::
Contains(Number x, Number y) const {
	return left <= x && x < left + width &&
		top <= y && y < top + height;
}



template <typename NumberT, typename ObjectT>
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
ForwardTreeTraversal() :
	position_(BoundingBox<Number>(0, 0, 0, 0), nullptr), depth_(0) {
}

template <typename NumberT, typename ObjectT>
void
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
StartAt(TreeNode<Object>* root, const BoundingBox<Number>& root_bounds) {
	position_.bounding_box = root_bounds;
	position_.node = root;
	depth_ = 0;
}

template <typename NumberT, typename ObjectT>
int
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GetDepth() const {
	return depth_;
}

template <typename NumberT, typename ObjectT>
detail::TreeNode<ObjectT>*
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GetNode() const {
	return position_.node;
}

template <typename NumberT, typename ObjectT>
const BoundingBox<NumberT>&
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GetNodeBoundingBox() const {
	return position_.bounding_box;
}

template <typename NumberT, typename ObjectT>
void
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GoTopLeft() {
	BoundingBox<Number>& bbox = position_.bounding_box;
	bbox.width = (Number)((typename MakeDistance<Number>::Type)bbox.width / 2);
	bbox.height = (Number)((typename MakeDistance<Number>::Type)bbox.height / 2);
	position_.node = position_.node->top_left;
	assert(position_.node != nullptr);
	depth_++;
}

template <typename NumberT, typename ObjectT>
void
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GoTopRight() {
	BoundingBox<Number>& bbox = position_.bounding_box;
	Number right = (Number)(bbox.left + bbox.width);
	bbox.left = (Number)(bbox.left +
			(Number)((typename MakeDistance<Number>::Type)bbox.width / 2));
	bbox.width = (Number)(right - bbox.left);
	bbox.height = (Number)((typename MakeDistance<Number>::Type)bbox.height / 2);
	position_.node = position_.node->top_right;
	assert(position_.node != nullptr);
	depth_++;
}

template <typename NumberT, typename ObjectT>
void
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GoBottomRight() {
	BoundingBox<Number>& bbox = position_.bounding_box;
	Number right = (Number)(bbox.left + bbox.width);
	bbox.left = (Number)(bbox.left +
			(Number)((typename MakeDistance<Number>::Type)bbox.width / 2));
	bbox.width = (Number)(right - bbox.left);
	Number bottom = (Number)(bbox.top + bbox.height);
	bbox.top = (Number)(bbox.top +
			(Number)((typename MakeDistance<Number>::Type)bbox.height / 2));
	bbox.height = (Number)(bottom - bbox.top);
	position_.node = position_.node->bottom_right;
	assert(position_.node != nullptr);
	depth_++;
}

template <typename NumberT, typename ObjectT>
void
	detail::ForwardTreeTraversal<NumberT, ObjectT>::
GoBottomLeft() {
	BoundingBox<Number>& bbox = position_.bounding_box;
	bbox.width = (Number)((typename MakeDistance<Number>::Type)bbox.width / 2);
	Number bottom = (Number)(bbox.top + bbox.height);
	bbox.top = (Number)(bbox.top +
			(Number)((typename MakeDistance<Number>::Type)bbox.height / 2));
	bbox.height = (Number)(bottom - bbox.top);
	position_.node = position_.node->bottom_left;
	assert(position_.node != nullptr);
	depth_++;
}



template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
StartAt(TreeNode<Object>* root, const BoundingBox<Number>& root_bounds) {
	ForwardTreeTraversal<Number, Object>::StartAt(root, root_bounds);
	position_.current_child = ChildPosition::kNone;
	position_stack_.clear();
}

template <typename NumberT, typename ObjectT>
detail::ChildPosition
	detail::FullTreeTraversal<NumberT, ObjectT>::
GetNodeCurrentChild() const {
	return position_.current_child;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
SetNodeCurrentChild(ChildPosition child_position) {
	position_.current_child = child_position;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoTopLeft() {
	assert((size_t)depth_ == position_stack_.size());
	position_.current_child = ChildPosition::kTopLeft;
	position_stack_.emplace_back(position_);
	ForwardTreeTraversal<Number, Object>::GoTopLeft();
	position_.current_child = ChildPosition::kNone;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoTopRight() {
	assert((size_t)depth_ == position_stack_.size());
	position_.current_child = ChildPosition::kTopRight;
	position_stack_.emplace_back(position_);
	ForwardTreeTraversal<Number, Object>::GoTopRight();
	position_.current_child = ChildPosition::kNone;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoBottomRight() {
	assert((size_t)depth_ == position_stack_.size());
	position_.current_child = ChildPosition::kBottomRight;
	position_stack_.emplace_back(position_);
	ForwardTreeTraversal<Number, Object>::GoBottomRight();
	position_.current_child = ChildPosition::kNone;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoBottomLeft() {
	assert((size_t)depth_ == position_stack_.size());
	position_.current_child = ChildPosition::kBottomLeft;
	position_stack_.emplace_back(position_);
	ForwardTreeTraversal<Number, Object>::GoBottomLeft();
	position_.current_child = ChildPosition::kNone;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoChild(TreeNode<Object>* child, ChildPosition child_pos,
		const BoundingBox<Number>& child_bounds) {
	assert((size_t)depth_ == position_stack_.size());
	assert(child != nullptr);
	position_.current_child = child_pos;
	position_stack_.emplace_back(position_);
	position_.bounding_box = child_bounds;
	position_.node = child;
	position_.current_child = ChildPosition::kNone;
	depth_++;
}

template <typename NumberT, typename ObjectT>
void
	detail::FullTreeTraversal<NumberT, ObjectT>::
GoUp() {
	assert((size_t)depth_ == position_stack_.size() && depth_ > 0);
	position_ = position_stack_.back();
	depth_--;
	position_stack_.pop_back();
}



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
Impl() : quadtree_(nullptr),
	object_chunk_(nullptr), object_chunk_prev_(nullptr), object_slot_(0),
	chunk_has_live_(false), current_object_(nullptr),
	query_region_(0,0,0,0), query_right_(0), query_bottom_(0),
	query_type_(QueryType::kEndOfQuery),
	free_ride_from_level_(LooseQuadtree<Number, Object, BoundingBoxExtractor>::Impl::kInternalMaxDepth) {
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
Acquire(typename LooseQuadtree<Number, Object, BoundingBoxExtractor>::Impl* quadtree,
		const BoundingBox<Number>* query_region, QueryType query_type) {
	assert(IsAvailable());
	assert(query_type != QueryType::kEndOfQuery);
	quadtree_ = quadtree;
	query_region_ = *query_region;
	query_right_ = query_region_.left + query_region_.width;
	query_bottom_ = query_region_.top + query_region_.height;
	query_type_ = query_type;
	free_ride_from_level_ =
		LooseQuadtree<Number, Object, BoundingBoxExtractor>::Impl::kInternalMaxDepth;
	if (quadtree->root_ == nullptr) {
		query_type_ = QueryType::kEndOfQuery;
	}
	else {
		quadtree_->running_queries_++;
		traversal_.StartAt(quadtree->root_, quadtree->bounding_box_);
		object_chunk_prev_ = nullptr;
		object_chunk_ = traversal_.GetNode()->objects_head;
		object_slot_ = 0;
		chunk_has_live_ = false;
		current_object_ = nullptr;
		Next();
	}
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
Release() {
	assert(!IsAvailable());
	quadtree_ = nullptr;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
IsAvailable() const {
	return quadtree_ == nullptr;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
EndOfQuery() const {
	assert(!IsAvailable());
	return query_type_ == QueryType::kEndOfQuery;
}


template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
ObjectT*
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
GetCurrent() const {
	assert(!IsAvailable());
	assert(!EndOfQuery());
	return current_object_;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
Next() {
	assert(!IsAvailable());
	assert(!EndOfQuery());
	do {
		if (object_chunk_ != nullptr) {
			const bool in_free_ride = (traversal_.GetDepth() >= free_ride_from_level_);
			detail::ObjectChunk<Object>* chunk = object_chunk_;
			std::size_t slot = object_slot_;
			bool has_live = chunk_has_live_;
			while (chunk != nullptr) {
				if (in_free_ride) {
					while (slot < detail::ObjectChunk<Object>::kCapacity) {
						Object* obj = chunk->slots[slot++];
						if (obj != nullptr) {
							object_chunk_ = chunk;
							object_slot_ = slot;
							chunk_has_live_ = true;
							current_object_ = obj;
							return;
						}
					}
				}
				else {
					switch (query_type_) {
					case QueryType::kIntersects:
						while (slot < detail::ObjectChunk<Object>::kCapacity) {
							Object* obj = chunk->slots[slot++];
							if (obj == nullptr) continue;
							has_live = true;
							BoundingBox<Number> object_bounds(0, 0, 0, 0);
							BoundingBoxExtractor::ExtractBoundingBox(obj, &object_bounds);
							if (!(query_right_ <= object_bounds.left ||
									object_bounds.left + object_bounds.width <= query_region_.left ||
									query_bottom_ <= object_bounds.top ||
									object_bounds.top + object_bounds.height <= query_region_.top)) {
								object_chunk_ = chunk;
								object_slot_ = slot;
								chunk_has_live_ = true;
								current_object_ = obj;
								return;
							}
						}
						break;
					case QueryType::kInside:
						while (slot < detail::ObjectChunk<Object>::kCapacity) {
							Object* obj = chunk->slots[slot++];
							if (obj == nullptr) continue;
							has_live = true;
							BoundingBox<Number> object_bounds(0, 0, 0, 0);
							BoundingBoxExtractor::ExtractBoundingBox(obj, &object_bounds);
							if (query_region_.left <= object_bounds.left &&
									query_right_ >= object_bounds.left + object_bounds.width &&
									query_region_.top <= object_bounds.top &&
									query_bottom_ >= object_bounds.top + object_bounds.height) {
								object_chunk_ = chunk;
								object_slot_ = slot;
								chunk_has_live_ = true;
								current_object_ = obj;
								return;
							}
						}
						break;
					case QueryType::kContains:
						while (slot < detail::ObjectChunk<Object>::kCapacity) {
							Object* obj = chunk->slots[slot++];
							if (obj == nullptr) continue;
							has_live = true;
							BoundingBox<Number> object_bounds(0, 0, 0, 0);
							BoundingBoxExtractor::ExtractBoundingBox(obj, &object_bounds);
							if (object_bounds.left <= query_region_.left &&
									object_bounds.left + object_bounds.width >= query_right_ &&
									object_bounds.top <= query_region_.top &&
									object_bounds.top + object_bounds.height >= query_bottom_) {
								object_chunk_ = chunk;
								object_slot_ = slot;
								chunk_has_live_ = true;
								current_object_ = obj;
								return;
							}
						}
						break;
					case QueryType::kEndOfQuery:
						assert(false);
						break;
					}
				}
				detail::ObjectChunk<Object>* next_chunk = chunk->next;
				// Unlink completely empty chunks only when no parallel query can hold a pointer to them
				if (!has_live && quadtree_->running_queries_ == 1) {
					if (object_chunk_prev_ == nullptr) {
						traversal_.GetNode()->objects_head = next_chunk;
					}
					else {
						object_chunk_prev_->next = next_chunk;
					}
					quadtree_->allocator_.Delete(chunk);
				}
				else {
					object_chunk_prev_ = chunk;
				}
				chunk = next_chunk;
				slot = 0;
				has_live = false;
			}
			object_chunk_ = nullptr;
			object_slot_ = 0;
			chunk_has_live_ = false;
		}

		do {
			detail::TreeNode<Object>* node = traversal_.GetNode();
			const BoundingBox<Number>& pbox = traversal_.GetNodeBoundingBox();
			const bool parent_free_ride = (traversal_.GetDepth() >= free_ride_from_level_);
			Number half_w =
				(Number)((typename detail::MakeDistance<Number>::Type)pbox.width / 2);
			Number half_h =
				(Number)((typename detail::MakeDistance<Number>::Type)pbox.height / 2);
			bool descended = false;
			switch (traversal_.GetNodeCurrentChild()) {
			case detail::ChildPosition::kNone:
				if (node->top_left != nullptr) {
					BoundingBox<Number> cbox(pbox.left, pbox.top, half_w, half_h);
					FitType fit = parent_free_ride ? FitType::kPartialFit : NodeFits(cbox);
					if (fit != FitType::kNoFit) {
						traversal_.GoChild(node->top_left, detail::ChildPosition::kTopLeft, cbox);
						if (!parent_free_ride && fit == FitType::kFreeRide) {
							free_ride_from_level_ = traversal_.GetDepth();
						}
						descended = true;
						break;
					}
				}
				// fall through
			case detail::ChildPosition::kTopLeft:
				if (node->top_right != nullptr) {
					Number right = (Number)(pbox.left + pbox.width);
					Number new_left = (Number)(pbox.left + half_w);
					BoundingBox<Number> cbox(new_left, pbox.top,
						(Number)(right - new_left), half_h);
					FitType fit = parent_free_ride ? FitType::kPartialFit : NodeFits(cbox);
					if (fit != FitType::kNoFit) {
						traversal_.GoChild(node->top_right, detail::ChildPosition::kTopRight, cbox);
						if (!parent_free_ride && fit == FitType::kFreeRide) {
							free_ride_from_level_ = traversal_.GetDepth();
						}
						descended = true;
						break;
					}
				}
				// fall through
			case detail::ChildPosition::kTopRight:
				if (node->bottom_right != nullptr) {
					Number right = (Number)(pbox.left + pbox.width);
					Number new_left = (Number)(pbox.left + half_w);
					Number bottom = (Number)(pbox.top + pbox.height);
					Number new_top = (Number)(pbox.top + half_h);
					BoundingBox<Number> cbox(new_left, new_top,
						(Number)(right - new_left), (Number)(bottom - new_top));
					FitType fit = parent_free_ride ? FitType::kPartialFit : NodeFits(cbox);
					if (fit != FitType::kNoFit) {
						traversal_.GoChild(node->bottom_right,
							detail::ChildPosition::kBottomRight, cbox);
						if (!parent_free_ride && fit == FitType::kFreeRide) {
							free_ride_from_level_ = traversal_.GetDepth();
						}
						descended = true;
						break;
					}
				}
				// fall through
			case detail::ChildPosition::kBottomRight:
				if (node->bottom_left != nullptr) {
					Number bottom = (Number)(pbox.top + pbox.height);
					Number new_top = (Number)(pbox.top + half_h);
					BoundingBox<Number> cbox(pbox.left, new_top,
						half_w, (Number)(bottom - new_top));
					FitType fit = parent_free_ride ? FitType::kPartialFit : NodeFits(cbox);
					if (fit != FitType::kNoFit) {
						traversal_.GoChild(node->bottom_left,
							detail::ChildPosition::kBottomLeft, cbox);
						if (!parent_free_ride && fit == FitType::kFreeRide) {
							free_ride_from_level_ = traversal_.GetDepth();
						}
						descended = true;
						break;
					}
				}
				// fall through
			case detail::ChildPosition::kBottomLeft:
				break;
			}
			if (descended) {
				object_chunk_prev_ = nullptr;
				object_chunk_ = traversal_.GetNode()->objects_head;
				object_slot_ = 0;
				chunk_has_live_ = false;
				break;
			}

#ifndef NDEBUG
			{
				int running_queries = 0;
				for (auto& query : quadtree_->query_pool_) {
					if (!query.IsAvailable() && !query.EndOfQuery()) running_queries++;
				}
				assert(running_queries == quadtree_->running_queries_);
			}
#endif

			//only run this if no parallel queries are running
			if (traversal_.GetDepth() > quadtree_->maximal_depth_ &&
					quadtree_->running_queries_ == 1) {
				detail::ObjectChunk<Object>* c = node->objects_head;
				node->objects_head = nullptr;
				while (c != nullptr) {
					detail::ObjectChunk<Object>* next_c = c->next;
					for (std::size_t i = 0; i < detail::ObjectChunk<Object>::kCapacity; i++) {
						if (c->slots[i] != nullptr) {
							quadtree_->Update(c->slots[i]);
							assert(c->slots[i] == nullptr);
						}
					}
					quadtree_->allocator_.Delete(c);
					c = next_c;
				}
			}

			if (traversal_.GetDepth() > 0) {
				bool remove_node = (node->objects_head == nullptr &&
						node->top_left == nullptr &&
						node->top_right == nullptr &&
						node->bottom_right == nullptr &&
						node->bottom_left == nullptr);
				traversal_.GoUp();

				// if the node is empty no other queries can be invalidated by deleting
				if (remove_node) {
					switch (traversal_.GetNodeCurrentChild()) {
					case detail::ChildPosition::kTopLeft:
						traversal_.GetNode()->top_left = nullptr;
						break;
					case detail::ChildPosition::kTopRight:
						traversal_.GetNode()->top_right = nullptr;
						break;
					case detail::ChildPosition::kBottomRight:
						traversal_.GetNode()->bottom_right = nullptr;
						break;
					case detail::ChildPosition::kBottomLeft:
						traversal_.GetNode()->bottom_left = nullptr;
						break;
					case detail::ChildPosition::kNone:
						assert(false);
					}
					quadtree_->allocator_.Delete(node);
				}

				if (free_ride_from_level_ == traversal_.GetDepth() + 1) {
					free_ride_from_level_ =
						LooseQuadtree<Number, Object,
							BoundingBoxExtractor>::Impl::kInternalMaxDepth;
				}
				continue;
			}
			else {
				// if the root is empty no other queries can be invalidated by deleting
				if (node->objects_head == nullptr &&
						node->top_left == nullptr &&
						node->top_right == nullptr &&
						node->bottom_right == nullptr &&
						node->bottom_left == nullptr) {
					assert(node == quadtree_->root_);
					assert(quadtree_->GetSize() == 0);
					assert(quadtree_->object_pointers_.size() == 0);
					quadtree_->allocator_.Delete(quadtree_->root_);
					quadtree_->root_ = nullptr;
					quadtree_->bounding_box_ = BoundingBox<Number>(0,0,0,0);
				}

				quadtree_->running_queries_--;
				query_type_ = QueryType::kEndOfQuery;
				return;
			}
		} while (true);
	} while (true);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::Impl::
NodeFits(const BoundingBox<Number>& node_bounds) const -> FitType {
	switch (query_type_) {
	case QueryType::kIntersects: {
		Number half_width =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.width / 2);
		Number half_height =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.height / 2);
		BoundingBox<Number> extended_bounds(
			(Number)(node_bounds.left - half_width),
			(Number)(node_bounds.top - half_height),
			(Number)(node_bounds.width * 2),
			(Number)(node_bounds.height * 2));
		if (query_right_ <= extended_bounds.left ||
				extended_bounds.left + extended_bounds.width <= query_region_.left ||
				query_bottom_ <= extended_bounds.top ||
				extended_bounds.top + extended_bounds.height <= query_region_.top) {
			return FitType::kNoFit;
		}
		if (query_region_.left <= node_bounds.left &&
				query_right_ >= node_bounds.left + node_bounds.width &&
				query_region_.top <= node_bounds.top &&
				query_bottom_ >= node_bounds.top + node_bounds.height) {
			return FitType::kFreeRide;
		}
		return FitType::kPartialFit;
	}
	case QueryType::kInside: {
		if (query_right_ <= node_bounds.left ||
				node_bounds.left + node_bounds.width <= query_region_.left ||
				query_bottom_ <= node_bounds.top ||
				node_bounds.top + node_bounds.height <= query_region_.top) {
			return FitType::kNoFit;
		}
		Number half_width =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.width / 2);
		Number half_height =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.height / 2);
		BoundingBox<Number> extended_bounds(
			(Number)(node_bounds.left - half_width),
			(Number)(node_bounds.top - half_height),
			(Number)(node_bounds.width * 2),
			(Number)(node_bounds.height * 2));
		if (query_region_.left <= extended_bounds.left &&
				query_right_ >= extended_bounds.left + extended_bounds.width &&
				query_region_.top <= extended_bounds.top &&
				query_bottom_ >= extended_bounds.top + extended_bounds.height) {
			return FitType::kFreeRide;
		}
		return FitType::kPartialFit;
	}
	case QueryType::kContains: {
		// Every object in this subtree has width and height <= max(node_bounds.width, node_bounds.height).
		// By monotonicity of addition (both integer and IEEE-754), if query.left + max_bb < query_right_
		// (or vertically for height), no object with obj.left <= query.left can reach query_right_.
		Number max_bb = node_bounds.width >= node_bounds.height ?
			node_bounds.width : node_bounds.height;
		if ((max_bb < query_region_.width && query_region_.left + max_bb < query_right_) ||
				(max_bb < query_region_.height && query_region_.top + max_bb < query_bottom_)) {
			return FitType::kNoFit;
		}
		Number half_width =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.width / 2);
		Number half_height =
			(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.height / 2);
		BoundingBox<Number> extended_bounds(
			(Number)(node_bounds.left - half_width),
			(Number)(node_bounds.top - half_height),
			(Number)(node_bounds.width * 2),
			(Number)(node_bounds.height * 2));
		if (!(extended_bounds.left <= query_region_.left &&
				extended_bounds.left + extended_bounds.width >= query_right_ &&
				extended_bounds.top <= query_region_.top &&
				extended_bounds.top + extended_bounds.height >= query_bottom_)) {
			return FitType::kNoFit;
		}
		return FitType::kPartialFit;
	}
	case QueryType::kEndOfQuery:
		assert(false);
	}
	return FitType::kNoFit;
}



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Impl() :
	root_(nullptr), bounding_box_(0, 0, 0, 0),
	object_pointers_(64, std::hash<Object*>(), std::equal_to<Object*>(),
		detail::BlocksAllocatorAdaptor<std::pair<const Object*, Object**>>(allocator_)),
	number_of_objects_(0), maximal_depth_(kInternalMinDepth),
	running_queries_(0) {
	assert(maximal_depth_ < kInternalMaxDepth);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
~Impl() {
	DeleteTree();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Insert(Object* object) {
	auto it = object_pointers_.find(object);
	if (it != object_pointers_.end()) {
		assert(*(it->second) == it->first);
		*(it->second) = nullptr;
		it->second = InsertIntoTree(object);
		return false;
	}
	Object** place = InsertIntoTree(object);
	object_pointers_.emplace(object, place);
	number_of_objects_++;
	RecalculateMaximalDepth();
	return true;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Update(Object* object) {
	return !Insert(object);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Remove(Object* object) {
	auto it = object_pointers_.find(object);
	if (it != object_pointers_.end()) {
		assert(*(it->second) == it->first);
		*(it->second) = nullptr;
		object_pointers_.erase(it);
		number_of_objects_--;
		RecalculateMaximalDepth();
		return true;
	}
	return false;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Contains(Object* object) const {
	return object_pointers_.find(object) != object_pointers_.end();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
QueryIntersectsRegion(const BoundingBox<Number>& region) -> Query {
	typename Query::Impl* query_impl = GetAvailableQueryFromPool();
	query_impl->Acquire(this, &region, Query::Impl::QueryType::kIntersects);
	return Query(query_impl);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
QueryInsideRegion(const BoundingBox<Number>& region) -> Query {
	typename Query::Impl* query_impl = GetAvailableQueryFromPool();
	query_impl->Acquire(this, &region, Query::Impl::QueryType::kInside);
	return Query(query_impl);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
QueryContainsRegion(const BoundingBox<Number>& region) -> Query {
	typename Query::Impl* query_impl = GetAvailableQueryFromPool();
	query_impl->Acquire(this, &region, Query::Impl::QueryType::kContains);
	return Query(query_impl);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
const BoundingBox<NumberT>&
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
GetBoundingBox() const {
	return bounding_box_;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
ForceCleanup() {
	Query query = QueryIntersectsRegion(bounding_box_);
	while (!query.EndOfQuery()) {
		query.Next();
	}
	allocator_.ReleaseFreeBlocks();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
int
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
GetSize() const {
	return number_of_objects_;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
Clear() {
	DeleteTree();
}



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
RecalculateMaximalDepth() {
	do {
		if (maximal_depth_ < kInternalMaxDepth &&
				number_of_objects_ > 1ll << (maximal_depth_ << 1)) {
			maximal_depth_++;
		}
		else if (maximal_depth_ > kInternalMinDepth &&
				number_of_objects_ <= 1ll << ((maximal_depth_ - 1) << 1)) {
			maximal_depth_--;
		}
		else {
			break;
		}
	} while (true);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
DeleteTree() {
	object_pointers_.clear();
	detail::FullTreeTraversal<Number, Object>& trav = internal_traversal_;
	trav.StartAt(root_, bounding_box_);
	while (root_ != nullptr) {
		assert(trav.GetDepth() >= 0 && trav.GetDepth() <= kInternalMaxDepth);
		detail::TreeNode<Object>* node = trav.GetNode();
		if (node->top_left != nullptr) {
			trav.GoTopLeft();
		}
		else if (node->top_right != nullptr) {
			trav.GoTopRight();
		}
		else if (node->bottom_right != nullptr) {
			trav.GoBottomRight();
		}
		else if (node->bottom_left != nullptr) {
			trav.GoBottomLeft();
		}
		else {
			detail::ObjectChunk<Object>* c = node->objects_head;
			while (c != nullptr) {
				detail::ObjectChunk<Object>* next_c = c->next;
				allocator_.Delete(c);
				c = next_c;
			}
			node->objects_head = nullptr;
			if (trav.GetDepth() > 0) {
				trav.GoUp();
				switch (trav.GetNodeCurrentChild()) {
				case detail::ChildPosition::kNone:
					assert(false);
					break;
				case detail::ChildPosition::kTopLeft:
					assert(node == trav.GetNode()->top_left);
					trav.GetNode()->top_left = nullptr;
					break;
				case detail::ChildPosition::kTopRight:
					assert(node == trav.GetNode()->top_right);
					trav.GetNode()->top_right = nullptr;
					break;
				case detail::ChildPosition::kBottomRight:
					assert(node == trav.GetNode()->bottom_right);
					trav.GetNode()->bottom_right = nullptr;
					break;
				case detail::ChildPosition::kBottomLeft:
					assert(node == trav.GetNode()->bottom_left);
					trav.GetNode()->bottom_left = nullptr;
					break;
				}
				allocator_.Delete(node);
			}
			else {
				assert(node == root_);
				allocator_.Delete(root_);
				root_ = nullptr;
			}
		}
	}

	bounding_box_ = BoundingBox<Number>(0, 0, 0, 0);
	number_of_objects_ = 0;
	maximal_depth_ = kInternalMinDepth;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
ObjectT**
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
InsertIntoTree(Object* object) {
	BoundingBox<Number> object_bounds(0,0,0,0);
	BoundingBoxExtractor::ExtractBoundingBox(object, &object_bounds);
	assert(object_bounds.width >= 0);
	assert(object_bounds.height >= 0);
	assert(object_bounds.left <= object_bounds.left + object_bounds.width);
	assert(object_bounds.top <= object_bounds.top + object_bounds.height);
	Number maximal_object_extent = object_bounds.width >= object_bounds.height ?
		object_bounds.width : object_bounds.height;
	if (maximal_object_extent < kMinimalObjectExtent) {
		maximal_object_extent = kMinimalObjectExtent;
	}
	Number object_center_x = (Number)(object_bounds.left +
		(Number)((typename detail::MakeDistance<Number>::Type)object_bounds.width / 2));
	Number object_center_y = (Number)(object_bounds.top +
		(Number)((typename detail::MakeDistance<Number>::Type)object_bounds.height / 2));

	if (root_ != nullptr) {
		assert(number_of_objects_ >= 0);
		assert(bounding_box_.width > 0);
		assert(bounding_box_.width == bounding_box_.height);

		int depth_increase = 0;
		while (!bounding_box_.Contains(object_center_x, object_center_y) ||
				maximal_object_extent > bounding_box_.width) {
			Number previous_size = bounding_box_.width;
			bounding_box_.width = (Number)(bounding_box_.width * 2);
			bounding_box_.height = bounding_box_.width;
			Number previous_half =
				(Number)((typename detail::MakeDistance<Number>::Type)previous_size / 2);
			Number bb_center_x = (Number)(bounding_box_.left + previous_half);
			Number bb_center_y = (Number)(bounding_box_.top + previous_half);
			detail::TreeNode<Object>* old_root = root_;
			root_ = allocator_.New<detail::TreeNode<Object>>(allocator_);
			if (object_center_x <= bb_center_x) {
				bounding_box_.left = (Number)(bounding_box_.left - previous_size);
				if (object_center_y <= bb_center_y) {
					bounding_box_.top = (Number)(bounding_box_.top - previous_size);
					root_->bottom_right = old_root;
				}
				else {
					root_->top_right = old_root;
				}
			}
			else {
				if (object_center_y <= bb_center_y) {
					bounding_box_.top = (Number)(bounding_box_.top - previous_size);
					root_->bottom_left = old_root;
				}
				else {
					root_->top_left = old_root;
				}
			}
			depth_increase++;
			assert(depth_increase < kInternalMaxDepth);
			(void)depth_increase;
			assert(bounding_box_.left < bounding_box_.left + bounding_box_.width);
			assert(bounding_box_.top < bounding_box_.top + bounding_box_.height);
			// If this happens with integral types you are close to get out of bounds
			// The bounding box of things should be at least 1/8 of the total interval spanned
			assert(!std::is_integral<Number>::value ||
				bounding_box_.width < std::numeric_limits<Number>::max() / 8 * 7);
			assert(!std::is_integral<Number>::value ||
				bounding_box_.height < std::numeric_limits<Number>::max() / 8 * 7);
		}

		detail::ForwardTreeTraversal<Number, Object> trav;
		trav.StartAt(root_, bounding_box_);
		do {
			const BoundingBox<Number>& node_bounds = trav.GetNodeBoundingBox();
			assert(node_bounds.Contains(object_center_x, object_center_y));
			Number maximal_bb_extent =
					node_bounds.width >= node_bounds.height ?
						node_bounds.width : node_bounds.height;
			Number half_bb_extent =
				(Number)((typename detail::MakeDistance<Number>::Type)maximal_bb_extent / 2);
			assert(maximal_object_extent <= maximal_bb_extent);

			if (maximal_object_extent > half_bb_extent ||
					trav.GetDepth() >= maximal_depth_) {
				break;
			}

			Number node_center_x = (Number)(node_bounds.left +
				(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.width / 2));
			Number node_center_y = (Number)(node_bounds.top +
				(Number)((typename detail::MakeDistance<Number>::Type)node_bounds.height / 2));

			detail::TreeNode<Object>* cur_node = trav.GetNode();
			if (object_center_x < node_center_x) {
				if (object_center_y < node_center_y) {
					if (cur_node->top_left == nullptr) {
						cur_node->top_left = allocator_.New<detail::TreeNode<Object>>(allocator_);
					}
					trav.GoTopLeft();
				}
				else {
					if (cur_node->bottom_left == nullptr) {
						cur_node->bottom_left = allocator_.New<detail::TreeNode<Object>>(allocator_);
					}
					trav.GoBottomLeft();
				}
			}
			else {
				if (object_center_y < node_center_y) {
					if (cur_node->top_right == nullptr) {
						cur_node->top_right = allocator_.New<detail::TreeNode<Object>>(allocator_);
					}
					trav.GoTopRight();
				}
				else {
					if (cur_node->bottom_right == nullptr) {
						cur_node->bottom_right = allocator_.New<detail::TreeNode<Object>>(allocator_);
					}
					trav.GoBottomRight();
				}
			}
		} while (true);

#ifndef NDEBUG
		BoundingBox<Number> effective_bounds = trav.GetNodeBoundingBox();
		Number half_width =
			(Number)((typename detail::MakeDistance<Number>::Type)effective_bounds.width / 2);
		Number half_height =
			(Number)((typename detail::MakeDistance<Number>::Type)effective_bounds.height / 2);
		effective_bounds.width = (Number)(effective_bounds.width * 2);
		effective_bounds.height = (Number)(effective_bounds.height * 2);
		effective_bounds.left = (Number)(effective_bounds.left - half_width);
		effective_bounds.top = (Number)(effective_bounds.top - half_height);
		assert(effective_bounds.Contains(object_bounds));
#endif

		detail::TreeNode<Object>* target = trav.GetNode();
		detail::ObjectChunk<Object>* head = target->objects_head;
		if (head != nullptr) {
			for (std::size_t i = 0; i < detail::ObjectChunk<Object>::kCapacity; i++) {
				if (head->slots[i] == nullptr) {
					head->slots[i] = object;
					return &head->slots[i];
				}
			}
		}
		detail::ObjectChunk<Object>* chunk = allocator_.New<detail::ObjectChunk<Object>>();
		chunk->next = head;
		chunk->slots[0] = object;
		for (std::size_t i = 1; i < detail::ObjectChunk<Object>::kCapacity; i++) {
			chunk->slots[i] = nullptr;
		}
		target->objects_head = chunk;
		return &chunk->slots[0];
	}
	else {
		assert(number_of_objects_ == 0);
		{
			bounding_box_.width =
				(Number)((typename detail::MakeDistance<Number>::Type)maximal_object_extent * 2 * 7 / 8);
			bounding_box_.height = bounding_box_.width;
			Number extent_half =
				(Number)((typename detail::MakeDistance<Number>::Type)bounding_box_.width / 2);
			bounding_box_.left = (Number)(object_center_x - extent_half);
			bounding_box_.top = (Number)(object_center_y - extent_half);
			assert(bounding_box_.left < bounding_box_.left + bounding_box_.width);
			assert(bounding_box_.top < bounding_box_.top + bounding_box_.height);
		}
		root_ = allocator_.New<detail::TreeNode<Object>>(allocator_);
		detail::ObjectChunk<Object>* chunk = allocator_.New<detail::ObjectChunk<Object>>();
		chunk->next = nullptr;
		chunk->slots[0] = object;
		for (std::size_t i = 1; i < detail::ObjectChunk<Object>::kCapacity; i++) {
			chunk->slots[i] = nullptr;
		}
		root_->objects_head = chunk;
		return &chunk->slots[0];
	}
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Impl::
GetAvailableQueryFromPool() -> typename Query::Impl* {
	for (auto it = query_pool_.begin(); it != query_pool_.end(); it++) {
		if (it->IsAvailable()) {
			return &*it;
		}
	}
	query_pool_.emplace_back();
	assert(query_pool_.back().IsAvailable());
	return &query_pool_.back();
}



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Insert(Object* object) {
	return impl_.Insert(object);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Update(Object* object) {
	return impl_.Update(object);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Remove(Object* object) {
	return impl_.Remove(object);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Contains(Object* object) const {
	return impl_.Contains(object);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
QueryIntersectsRegion(const BoundingBox<Number>& region) -> Query {
	return impl_.QueryIntersectsRegion(region);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
QueryInsideRegion(const BoundingBox<Number>& region) -> Query {
	return impl_.QueryInsideRegion(region);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
QueryContainsRegion(const BoundingBox<Number>& region) -> Query {
	return impl_.QueryContainsRegion(region);
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
const BoundingBox<NumberT>&
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
GetLooseBoundingBox() const {
	return impl_.GetBoundingBox();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
ForceCleanup() {
	impl_.ForceCleanup();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
int
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
GetSize() const {
	return impl_.GetSize();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
IsEmpty() const {
	return impl_.GetSize() == 0;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::
Clear() {
	impl_.Clear();
}



template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
Query(Impl* pimpl) : pimpl_(pimpl) {
	assert(pimpl_ != nullptr);
	assert(!pimpl_->IsAvailable());
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
~Query() {
	if (pimpl_ != nullptr) {
		pimpl_->Release();
		assert(pimpl_->IsAvailable());
		pimpl_ = nullptr;
	}
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
Query(Query&& other) : pimpl_(other.pimpl_) {
	other.pimpl_ = nullptr;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
auto
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
operator=(Query&& other) -> Query& {
	this->~Query();
	pimpl_ = other.pimpl_;
	other.pimpl_ = nullptr;
	return *this;
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
bool
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
EndOfQuery() const {
	return pimpl_->EndOfQuery();
}


template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
ObjectT*
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
GetCurrent() const {
	return pimpl_->GetCurrent();
}

template <typename NumberT, typename ObjectT, typename BoundingBoxExtractorT>
void
	LooseQuadtree<NumberT, ObjectT, BoundingBoxExtractorT>::Query::
Next() {
	pimpl_->Next();
}



} //loose_quadtree

#endif //LOOSEQUADTREE_LOOSEQUADTREE_IMPL_H
