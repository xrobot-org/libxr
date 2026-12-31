/**
 * @file test_rbt.cpp
 * @brief 检查红黑树的插入、查找、有序遍历和删除计数。 /
 * Tests red-black tree insertion, lookup, ordered traversal and deletion counts.
 */

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_rbt()
{
  LibXR::RBTree<int> rbt([](const int& a, const int& b) { return (a > b) - (a < b); });
  LibXR::RBTree<int>::Node<int> nodes[100];
  for (int i = 0; i < 100; i++)
  {
    nodes[i] = i;
    rbt.Insert(nodes[i], i);
  }
  LibXR::RBTree<int>::Node<int>* pos = nullptr;
  for (int i = 0; i < 100; i++)
  {
    pos = rbt.ForeachDisc(pos);
    TEST_ASSERT(*pos == i);
  }
  TEST_ASSERT(rbt.GetNum() == 100);
  int arg = 0;
  rbt.Foreach<int>(
      [&](LibXR::RBTree<int>::Node<int>& n)
      {
        TEST_ASSERT(++arg == n + 1);
        return LibXR::ErrorCode::OK;
      });
  for (int i = 0; i < 100; i++)
  {
    rbt.Delete(nodes[i]);
    TEST_ASSERT(rbt.GetNum() == 99 - i);
  }
  TEST_ASSERT(rbt.GetNum() == 0);

  LibXR::RBTree<uint32_t> u32_rbt([](const uint32_t& a, const uint32_t& b)
                                  { return (a > b) - (a < b); });
  constexpr uint32_t KEYS[] = {0U, 1U, 0x7FFFFFFFU, 0x80000000U, 0xFFFFFFFFU};
  LibXR::RBTree<uint32_t>::Node<uint32_t> u32_nodes[std::size(KEYS)];
  for (size_t i = 0; i < std::size(KEYS); i++)
  {
    u32_nodes[i] = KEYS[i];
    u32_rbt.Insert(u32_nodes[i], KEYS[i]);
  }
  LibXR::RBTree<uint32_t>::Node<uint32_t>* u32_pos = nullptr;
  for (size_t i = 0; i < std::size(KEYS); i++)
  {
    u32_pos = u32_rbt.ForeachDisc(u32_pos);
    TEST_ASSERT(u32_pos != nullptr && *u32_pos == KEYS[i] &&
                u32_rbt.Search<uint32_t>(KEYS[i]) == &u32_nodes[i]);
  }
}
